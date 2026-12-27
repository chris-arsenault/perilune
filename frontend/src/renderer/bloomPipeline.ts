/**
 * Multi-pass half-resolution additive HDR bloom pipeline for WebGL2.
 *
 * Architecture:
 *   1. Emissive extraction pass (`beginExtraction()`): renders depth occluders
 *      into a half-res depth buffer and then draws only glowing vector segments
 *      (`glowWeight > 0`: DPS plume, RCS jets, radar beams, guidance arrows,
 *      touchdown contact rings) into `fboA`.
 *   2. Separable 9-tap Gaussian blur (`blurAndComposite()`): runs 2 horizontal +
 *      vertical blur ping-pong passes between `fboA` and `fboB` for crisp optical
 *      halation without muddy artifacts.
 *   3. Additive HDR composite onto the main default framebuffer with soft HDR
 *      knee tone-mapping.
 *
 * Uses `RGBA16F` when `EXT_color_buffer_float` is available, falling back
 * transparently to `RGBA8` on constrained WebGL2 contexts.
 */

import { createShaderProgram } from "./linePipeline";
import { BLOOM_BLUR_FS, BLOOM_COMPOSITE_FS, FULLSCREEN_QUAD_VS } from "./shaders";

export class BloomPipeline {
  private readonly gl: WebGL2RenderingContext;
  private readonly supportsHalfFloat: boolean;

  private readonly blurProg: WebGLProgram;
  private readonly blurTexLoc: WebGLUniformLocation | null;
  private readonly blurStepLoc: WebGLUniformLocation | null;

  private readonly compositeProg: WebGLProgram;
  private readonly compTexLoc: WebGLUniformLocation | null;
  private readonly compIntensityLoc: WebGLUniformLocation | null;

  private readonly emptyVao: WebGLVertexArrayObject;

  private fboA: WebGLFramebuffer | null = null;
  private texA: WebGLTexture | null = null;
  private depthRbA: WebGLRenderbuffer | null = null;

  private fboB: WebGLFramebuffer | null = null;
  private texB: WebGLTexture | null = null;

  private width = 0;
  private height = 0;
  private ready = false;

  constructor(gl: WebGL2RenderingContext) {
    this.gl = gl;
    // Enable floating-point FBO rendering if supported for true HDR bloom
    this.supportsHalfFloat = Boolean(gl.getExtension("EXT_color_buffer_float"));

    this.blurProg = createShaderProgram(gl, FULLSCREEN_QUAD_VS, BLOOM_BLUR_FS);
    this.blurTexLoc = gl.getUniformLocation(this.blurProg, "uTexture");
    this.blurStepLoc = gl.getUniformLocation(this.blurProg, "uTexelStep");

    this.compositeProg = createShaderProgram(gl, FULLSCREEN_QUAD_VS, BLOOM_COMPOSITE_FS);
    this.compTexLoc = gl.getUniformLocation(this.compositeProg, "uBloomTex");
    this.compIntensityLoc = gl.getUniformLocation(this.compositeProg, "uIntensity");

    const vao = gl.createVertexArray();
    if (!vao) {
      throw new Error("WebGL2 failed to create fullscreen bloom VAO.");
    }
    this.emptyVao = vao;
  }

  get bloomWidth(): number {
    return this.width;
  }

  get bloomHeight(): number {
    return this.height;
  }

  get isReady(): boolean {
    return this.ready;
  }

  /** Allocate or resize half-resolution ping-pong FBOs to match main canvas pixels. */
  resize(mainWidthPx: number, mainHeightPx: number): void {
    const nextW = Math.max(2, Math.floor(mainWidthPx * 0.5));
    const nextH = Math.max(2, Math.floor(mainHeightPx * 0.5));
    if (nextW === this.width && nextH === this.height && this.ready) {
      return;
    }

    this.releaseTargets();
    this.width = nextW;
    this.height = nextH;

    const gl = this.gl;
    const internalFormat = this.supportsHalfFloat ? gl.RGBA16F : gl.RGBA8;
    const pixelType = this.supportsHalfFloat ? gl.HALF_FLOAT : gl.UNSIGNED_BYTE;

    const createColorTex = (): WebGLTexture | null => {
      const tex = gl.createTexture();
      if (!tex) {
        return null;
      }
      gl.bindTexture(gl.TEXTURE_2D, tex);
      gl.texImage2D(gl.TEXTURE_2D, 0, internalFormat, nextW, nextH, 0, gl.RGBA, pixelType, null);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
      gl.bindTexture(gl.TEXTURE_2D, null);
      return tex;
    };

    this.texA = createColorTex();
    this.texB = createColorTex();
    this.fboA = gl.createFramebuffer();
    this.fboB = gl.createFramebuffer();
    this.depthRbA = gl.createRenderbuffer();

    if (!this.texA || !this.texB || !this.fboA || !this.fboB || !this.depthRbA) {
      this.releaseTargets();
      return;
    }

    // FBO A: emissive extraction target + depth buffer so solid hulls occlude blooms
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.fboA);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, this.texA, 0);
    gl.bindRenderbuffer(gl.RENDERBUFFER, this.depthRbA);
    gl.renderbufferStorage(gl.RENDERBUFFER, gl.DEPTH_COMPONENT24, nextW, nextH);
    gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.RENDERBUFFER, this.depthRbA);
    const statusA = gl.checkFramebufferStatus(gl.FRAMEBUFFER);

    // FBO B: separable horizontal blur intermediate target
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.fboB);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, this.texB, 0);
    const statusB = gl.checkFramebufferStatus(gl.FRAMEBUFFER);

    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.bindRenderbuffer(gl.RENDERBUFFER, null);

    this.ready = statusA === gl.FRAMEBUFFER_COMPLETE && statusB === gl.FRAMEBUFFER_COMPLETE;
    if (!this.ready) {
      this.releaseTargets();
    }
  }

  /** Bind half-res `fboA` and clear color + depth for emissive bloom extraction. */
  beginExtraction(): boolean {
    if (!this.ready || !this.fboA) {
      return false;
    }
    const gl = this.gl;
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.fboA);
    gl.viewport(0, 0, this.width, this.height);
    gl.clearColor(0, 0, 0, 0);
    gl.clearDepth(1.0);
    gl.depthMask(true);
    gl.colorMask(true, true, true, true);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    return true;
  }

  /**
   * Run 2-iteration separable Gaussian blur on `fboA` <-> `fboB` and additively
   * composite the soft HDR halation onto the main framebuffer.
   */
  blurAndComposite(mainWidthPx: number, mainHeightPx: number, intensity = 0.85): void {
    if (!this.ready || !this.fboA || !this.fboB || !this.texA || !this.texB) {
      return;
    }
    const gl = this.gl;
    gl.disable(gl.DEPTH_TEST);
    gl.depthMask(false);
    gl.disable(gl.BLEND);
    gl.bindVertexArray(this.emptyVao);

    // Two blur passes (tight inner halo + wide subtle optical bloom)
    gl.useProgram(this.blurProg);
    gl.uniform1i(this.blurTexLoc, 0);
    gl.activeTexture(gl.TEXTURE0);

    const scales = [1.0, 2.0];
    for (const spread of scales) {
      // Horizontal pass: texA -> fboB
      gl.bindFramebuffer(gl.FRAMEBUFFER, this.fboB);
      gl.viewport(0, 0, this.width, this.height);
      gl.bindTexture(gl.TEXTURE_2D, this.texA);
      gl.uniform2f(this.blurStepLoc, spread / this.width, 0);
      gl.drawArrays(gl.TRIANGLES, 0, 3);

      // Vertical pass: texB -> fboA
      gl.bindFramebuffer(gl.FRAMEBUFFER, this.fboA);
      gl.viewport(0, 0, this.width, this.height);
      gl.bindTexture(gl.TEXTURE_2D, this.texB);
      gl.uniform2f(this.blurStepLoc, 0, spread / this.height);
      gl.drawArrays(gl.TRIANGLES, 0, 3);
    }

    // Additive HDR composite onto default framebuffer
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, mainWidthPx, mainHeightPx);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE);

    gl.useProgram(this.compositeProg);
    gl.uniform1i(this.compTexLoc, 0);
    gl.uniform1f(this.compIntensityLoc, intensity);
    gl.bindTexture(gl.TEXTURE_2D, this.texA);
    gl.drawArrays(gl.TRIANGLES, 0, 3);

    gl.bindTexture(gl.TEXTURE_2D, null);
    gl.bindVertexArray(null);
  }

  private releaseTargets(): void {
    const gl = this.gl;
    if (this.fboA) gl.deleteFramebuffer(this.fboA);
    if (this.fboB) gl.deleteFramebuffer(this.fboB);
    if (this.texA) gl.deleteTexture(this.texA);
    if (this.texB) gl.deleteTexture(this.texB);
    if (this.depthRbA) gl.deleteRenderbuffer(this.depthRbA);
    this.fboA = null;
    this.fboB = null;
    this.texA = null;
    this.texB = null;
    this.depthRbA = null;
    this.ready = false;
  }

  dispose(): void {
    this.releaseTargets();
    const gl = this.gl;
    gl.deleteProgram(this.blurProg);
    gl.deleteProgram(this.compositeProg);
    gl.deleteVertexArray(this.emptyVao);
  }
}
