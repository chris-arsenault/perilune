/**
 * Full-scene Linear HDR (`RGBA16F`) & Multi-Pass Dual-Kawase Optical Bloom +
 * Configurable AgX-Inspired Filmic Tone-Mapping Pipeline for WebGL2 (with
 * Classic half-resolution 2-iteration separable Gaussian bloom fallback and
 * automatic `RGBA8` LDR fallback when `EXT_color_buffer_float` is absent).
 *
 * HDR Filmic Architecture:
 *   1. Full-Scene HDR Target (`beginSceneHdr()`): binds full-resolution `RGBA16F`
 *      color + `DEPTH_COMPONENT24` target (`sceneFbo`) so additive glowing vectors
 *      and fills accumulate linearly above `1.0`.
 *   2. Emissive Extraction (`beginExtraction()`): binds `1/2`-res `levels[0]`
 *      with depth buffer so 3D occluders mask blooms cleanly (or draws directly
 *      with `depthTest: false` for 2D vector scenes).
 *   3. 4-Level Dual-Kawase Optical Bloom Pyramid (`composeHdrFilmic()`):
 *      `1/2 -> 1/4 -> 1/8 -> 1/16` downsample + weighted additive upsample
 *      combining a razor-tight phosphor core with wide silky optical halation.
 *   4. Optional Horizontal Anamorphic Optical Streak (`1/4` res `streakFbo`):
 *      luminance-thresholded 9-tap horizontal flare gated by `anamorphicEnabled`
 *      (defaults to `false` in 2D presets, `true` in 3D presets when
 *      `anamorphicIntensity > 0.01`).
 *   5. Configurable AgX-Inspired Filmic HDR Composite onto default framebuffer
 *      `null`: preserves exact void black and crisp midtones while rolling
 *      `> 1.0` HDR peaks smoothly along a configurable desaturation & shoulder curve.
 */

import { createShaderProgram } from "./linePipeline";
import {
  ANAMORPHIC_STREAK_FS,
  BLOOM_BLUR_FS,
  BLOOM_COMPOSITE_FS,
  FULLSCREEN_QUAD_VS,
  HDR_FILMIC_COMPOSITE_FS,
  KAWASE_DOWN_FS,
  KAWASE_UP_FS,
} from "./shaders";

/** Pre-allocated options struct passed into `BloomPipeline.composeHdrFilmic`. */
export interface HdrFilmicCompositeOptions {
  bloomEnabled: boolean;
  bloomIntensity: number;
  /**
   * Explicitly enable or disable the horizontal anamorphic optical streak pass.
   * When omitted (`undefined`), defaults to `true` so 3D callers controlling
   * `anamorphicIntensity` directly preserve exact behavior; 2D presets default
   * this to `false`.
   */
  anamorphicEnabled?: boolean;
  anamorphicIntensity: number;
  aerialHazeIntensity: number;
  aerialColorR: number;
  aerialColorG: number;
  aerialColorB: number;
  /**
   * AgX chromaticity desaturation strength in `[0, 1]`.
   * Defaults to `1.0` (exact 3D filmic roll-off toward white-gold); lower
   * values preserve vivid saturated neon hues in 2D vector scenes.
   */
  agxDesaturation?: number;
  /**
   * AgX C1-continuous rational shoulder knee in `[0.5, 0.99]`.
   * Defaults to `0.82` (exact 3D Perilune shoulder).
   */
  agxShoulderKnee?: number;
}

/** Default 3D filmic composite preset matching Perilune's classic look. */
export const DEFAULT_3D_HDR_COMPOSITE_OPTIONS: Readonly<HdrFilmicCompositeOptions> = {
  bloomEnabled: true,
  bloomIntensity: 0.9,
  anamorphicEnabled: true,
  anamorphicIntensity: 0,
  aerialHazeIntensity: 0,
  aerialColorR: 0.045,
  aerialColorG: 0.145,
  aerialColorB: 0.31,
  agxDesaturation: 1.0,
  agxShoulderKnee: 0.82,
};

/** Default 2D HD vector composite preset (`anamorphicEnabled: false`, vivid hue retention). */
export const DEFAULT_2D_HDR_COMPOSITE_OPTIONS: Readonly<HdrFilmicCompositeOptions> = {
  bloomEnabled: true,
  bloomIntensity: 0.75,
  anamorphicEnabled: false,
  anamorphicIntensity: 0,
  aerialHazeIntensity: 0,
  aerialColorR: 0,
  aerialColorG: 0,
  aerialColorB: 0,
  agxDesaturation: 0.35,
  agxShoulderKnee: 0.86,
};

/** Create a mutable `HdrFilmicCompositeOptions` object from a `"2d"` (default) or `"3d"` preset. */
export function createHdrCompositeOptions(
  overrides?: Partial<HdrFilmicCompositeOptions>,
  preset: "2d" | "3d" = "2d"
): HdrFilmicCompositeOptions {
  const base =
    preset === "3d" ? DEFAULT_3D_HDR_COMPOSITE_OPTIONS : DEFAULT_2D_HDR_COMPOSITE_OPTIONS;
  return { ...base, ...overrides };
}

/** Resolution descriptor for a single Dual-Kawase bloom pyramid mip level. */
export interface BloomPyramidLevelDim {
  readonly width: number;
  readonly height: number;
}

interface PyramidLevel {
  fbo: WebGLFramebuffer | null;
  tex: WebGLTexture | null;
  width: number;
  height: number;
}

const PYRAMID_LEVEL_COUNT = 4;

export class BloomPipeline {
  private readonly gl: WebGL2RenderingContext;
  private readonly supportsHalfFloat: boolean;

  // Classic 2-pass separable Gaussian blur & additive composite programs
  private readonly blurProg: WebGLProgram;
  private readonly blurTexLoc: WebGLUniformLocation | null;
  private readonly blurStepLoc: WebGLUniformLocation | null;

  private readonly compositeProg: WebGLProgram;
  private readonly compTexLoc: WebGLUniformLocation | null;
  private readonly compIntensityLoc: WebGLUniformLocation | null;

  // Dual-Kawase pyramid, anamorphic streak & AgX filmic HDR composite programs
  private readonly kawaseDownProg: WebGLProgram;
  private readonly kdTexLoc: WebGLUniformLocation | null;
  private readonly kdHalfPixelLoc: WebGLUniformLocation | null;
  private readonly kdOffsetLoc: WebGLUniformLocation | null;

  private readonly kawaseUpProg: WebGLProgram;
  private readonly kuTexLoc: WebGLUniformLocation | null;
  private readonly kuHalfPixelLoc: WebGLUniformLocation | null;
  private readonly kuOffsetLoc: WebGLUniformLocation | null;
  private readonly kuWeightLoc: WebGLUniformLocation | null;

  private readonly anamorphicProg: WebGLProgram;
  private readonly anaTexLoc: WebGLUniformLocation | null;
  private readonly anaStepLoc: WebGLUniformLocation | null;

  private readonly hdrCompositeProg: WebGLProgram;
  private readonly hcSceneTexLoc: WebGLUniformLocation | null;
  private readonly hcBloomTexLoc: WebGLUniformLocation | null;
  private readonly hcAnamorphicTexLoc: WebGLUniformLocation | null;
  private readonly hcBloomEnabledLoc: WebGLUniformLocation | null;
  private readonly hcBloomIntensityLoc: WebGLUniformLocation | null;
  private readonly hcAnamorphicIntensityLoc: WebGLUniformLocation | null;
  private readonly hcAerialHazeLoc: WebGLUniformLocation | null;
  private readonly hcAerialColorLoc: WebGLUniformLocation | null;
  private readonly hcAgxDesatLoc: WebGLUniformLocation | null;
  private readonly hcAgxKneeLoc: WebGLUniformLocation | null;

  private readonly emptyVao: WebGLVertexArrayObject;

  // Full-resolution linear HDR scene target
  private sceneFbo: WebGLFramebuffer | null = null;
  private sceneTex: WebGLTexture | null = null;
  private sceneDepthRb: WebGLRenderbuffer | null = null;

  // 4-level Dual-Kawase pyramid (1/2, 1/4, 1/8, 1/16), with depth buffer on levels[0]
  private readonly levels: [PyramidLevel, PyramidLevel, PyramidLevel, PyramidLevel] = [
    { fbo: null, tex: null, width: 0, height: 0 },
    { fbo: null, tex: null, width: 0, height: 0 },
    { fbo: null, tex: null, width: 0, height: 0 },
    { fbo: null, tex: null, width: 0, height: 0 },
  ];
  private bloomDepthRb: WebGLRenderbuffer | null = null;

  // Half-res scratch FBO (classic Gaussian ping-pong + final HDR multi-octave bloom output)
  private classicScratchFbo: WebGLFramebuffer | null = null;
  private classicScratchTex: WebGLTexture | null = null;

  // Quarter-res horizontal anamorphic optical streak target (no aliasing with pyramid levels)
  private streakFbo: WebGLFramebuffer | null = null;
  private streakTex: WebGLTexture | null = null;

  // Pre-allocated public dimension view (zero per-frame allocations)
  private readonly levelDimsCache: [
    { width: number; height: number },
    { width: number; height: number },
    { width: number; height: number },
    { width: number; height: number },
  ] = [
    { width: 0, height: 0 },
    { width: 0, height: 0 },
    { width: 0, height: 0 },
    { width: 0, height: 0 },
  ];

  private mainWidth = 0;
  private mainHeight = 0;
  private usingHalfFloat = false;
  private ready = false;

  constructor(gl: WebGL2RenderingContext) {
    this.gl = gl;
    // Enable floating-point FBO rendering if supported for true linear HDR bloom
    const hasColorBufferFloat = Boolean(gl.getExtension("EXT_color_buffer_float"));
    gl.getExtension("OES_texture_float_linear");
    this.supportsHalfFloat = hasColorBufferFloat;

    this.blurProg = createShaderProgram(gl, FULLSCREEN_QUAD_VS, BLOOM_BLUR_FS);
    this.blurTexLoc = gl.getUniformLocation(this.blurProg, "uTexture");
    this.blurStepLoc = gl.getUniformLocation(this.blurProg, "uTexelStep");

    this.compositeProg = createShaderProgram(gl, FULLSCREEN_QUAD_VS, BLOOM_COMPOSITE_FS);
    this.compTexLoc = gl.getUniformLocation(this.compositeProg, "uBloomTex");
    this.compIntensityLoc = gl.getUniformLocation(this.compositeProg, "uIntensity");

    this.kawaseDownProg = createShaderProgram(gl, FULLSCREEN_QUAD_VS, KAWASE_DOWN_FS);
    this.kdTexLoc = gl.getUniformLocation(this.kawaseDownProg, "uTexture");
    this.kdHalfPixelLoc = gl.getUniformLocation(this.kawaseDownProg, "uHalfPixel");
    this.kdOffsetLoc = gl.getUniformLocation(this.kawaseDownProg, "uOffset");

    this.kawaseUpProg = createShaderProgram(gl, FULLSCREEN_QUAD_VS, KAWASE_UP_FS);
    this.kuTexLoc = gl.getUniformLocation(this.kawaseUpProg, "uTexture");
    this.kuHalfPixelLoc = gl.getUniformLocation(this.kawaseUpProg, "uHalfPixel");
    this.kuOffsetLoc = gl.getUniformLocation(this.kawaseUpProg, "uOffset");
    this.kuWeightLoc = gl.getUniformLocation(this.kawaseUpProg, "uWeight");

    this.anamorphicProg = createShaderProgram(gl, FULLSCREEN_QUAD_VS, ANAMORPHIC_STREAK_FS);
    this.anaTexLoc = gl.getUniformLocation(this.anamorphicProg, "uTexture");
    this.anaStepLoc = gl.getUniformLocation(this.anamorphicProg, "uTexelStep");

    this.hdrCompositeProg = createShaderProgram(gl, FULLSCREEN_QUAD_VS, HDR_FILMIC_COMPOSITE_FS);
    this.hcSceneTexLoc = gl.getUniformLocation(this.hdrCompositeProg, "uSceneTex");
    this.hcBloomTexLoc = gl.getUniformLocation(this.hdrCompositeProg, "uBloomTex");
    this.hcAnamorphicTexLoc = gl.getUniformLocation(this.hdrCompositeProg, "uAnamorphicTex");
    this.hcBloomEnabledLoc = gl.getUniformLocation(this.hdrCompositeProg, "uBloomEnabled");
    this.hcBloomIntensityLoc = gl.getUniformLocation(this.hdrCompositeProg, "uBloomIntensity");
    this.hcAnamorphicIntensityLoc = gl.getUniformLocation(
      this.hdrCompositeProg,
      "uAnamorphicIntensity"
    );
    this.hcAerialHazeLoc = gl.getUniformLocation(this.hdrCompositeProg, "uAerialHaze");
    this.hcAerialColorLoc = gl.getUniformLocation(this.hdrCompositeProg, "uAerialColor");
    this.hcAgxDesatLoc = gl.getUniformLocation(this.hdrCompositeProg, "uAgxDesaturation");
    this.hcAgxKneeLoc = gl.getUniformLocation(this.hdrCompositeProg, "uAgxShoulderKnee");

    const vao = gl.createVertexArray();
    if (!vao) {
      throw new Error("WebGL2 failed to create fullscreen bloom VAO.");
    }
    this.emptyVao = vao;
  }

  get bloomWidth(): number {
    return this.levels[0].width;
  }

  get bloomHeight(): number {
    return this.levels[0].height;
  }

  get sceneWidth(): number {
    return this.mainWidth;
  }

  get sceneHeight(): number {
    return this.mainHeight;
  }

  get isReady(): boolean {
    return this.ready;
  }

  get isHdrFloat(): boolean {
    return this.usingHalfFloat;
  }

  /** Inspect current 4-level Dual-Kawase pyramid dimensions (`1/2, 1/4, 1/8, 1/16`). */
  getPyramidDimensions(): readonly BloomPyramidLevelDim[] {
    for (let i = 0; i < PYRAMID_LEVEL_COUNT; i++) {
      const dst = this.levelDimsCache[i];
      const src = this.levels[i];
      if (dst && src) {
        dst.width = src.width;
        dst.height = src.height;
      }
    }
    return this.levelDimsCache;
  }

  /** Allocate or resize full-res HDR scene target, 4-level Kawase pyramid, scratch & streak FBOs. */
  resize(mainWidthPx: number, mainHeightPx: number): void {
    const nextMainW = Math.max(2, Math.floor(mainWidthPx));
    const nextMainH = Math.max(2, Math.floor(mainHeightPx));
    if (nextMainW === this.mainWidth && nextMainH === this.mainHeight && this.ready) {
      return;
    }

    this.releaseTargets();

    // Prefer RGBA16F when EXT_color_buffer_float is available; fall back cleanly to RGBA8 if incomplete
    if (this.supportsHalfFloat && this.allocateTargets(nextMainW, nextMainH, true)) {
      this.mainWidth = nextMainW;
      this.mainHeight = nextMainH;
      this.usingHalfFloat = true;
      this.ready = true;
      return;
    }
    if (this.allocateTargets(nextMainW, nextMainH, false)) {
      this.mainWidth = nextMainW;
      this.mainHeight = nextMainH;
      this.usingHalfFloat = false;
      this.ready = true;
      return;
    }
    this.releaseTargets();
  }

  private allocateTargets(mainW: number, mainH: number, useHalfFloat: boolean): boolean {
    this.releaseTargets();
    const gl = this.gl;
    const internalFormat = useHalfFloat ? gl.RGBA16F : gl.RGBA8;
    const pixelType = useHalfFloat ? gl.HALF_FLOAT : gl.UNSIGNED_BYTE;

    const createColorTex = (w: number, h: number): WebGLTexture | null => {
      const tex = gl.createTexture();
      if (!tex) {
        return null;
      }
      gl.bindTexture(gl.TEXTURE_2D, tex);
      gl.texImage2D(gl.TEXTURE_2D, 0, internalFormat, w, h, 0, gl.RGBA, pixelType, null);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
      gl.bindTexture(gl.TEXTURE_2D, null);
      return tex;
    };

    // 1. Full-resolution Linear HDR Scene Target + DEPTH_COMPONENT24
    this.sceneTex = createColorTex(mainW, mainH);
    this.sceneFbo = gl.createFramebuffer();
    this.sceneDepthRb = gl.createRenderbuffer();
    if (!this.sceneTex || !this.sceneFbo || !this.sceneDepthRb) {
      this.releaseTargets();
      return false;
    }
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.sceneFbo);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, this.sceneTex, 0);
    gl.bindRenderbuffer(gl.RENDERBUFFER, this.sceneDepthRb);
    gl.renderbufferStorage(gl.RENDERBUFFER, gl.DEPTH_COMPONENT24, mainW, mainH);
    gl.framebufferRenderbuffer(
      gl.FRAMEBUFFER,
      gl.DEPTH_ATTACHMENT,
      gl.RENDERBUFFER,
      this.sceneDepthRb
    );
    if (gl.checkFramebufferStatus(gl.FRAMEBUFFER) !== gl.FRAMEBUFFER_COMPLETE) {
      gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      gl.bindRenderbuffer(gl.RENDERBUFFER, null);
      this.releaseTargets();
      return false;
    }

    // 2. 4-Level Dual-Kawase Bloom Pyramid (1/2, 1/4, 1/8, 1/16, min 2x2)
    this.bloomDepthRb = gl.createRenderbuffer();
    if (!this.bloomDepthRb) {
      gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      gl.bindRenderbuffer(gl.RENDERBUFFER, null);
      this.releaseTargets();
      return false;
    }

    for (let i = 0; i < PYRAMID_LEVEL_COUNT; i++) {
      const lvl = this.levels[i];
      if (!lvl) {
        continue;
      }
      const divisor = 1 << (i + 1);
      const w = Math.max(2, Math.floor(mainW / divisor));
      const h = Math.max(2, Math.floor(mainH / divisor));
      const tex = createColorTex(w, h);
      const fbo = gl.createFramebuffer();
      if (!tex || !fbo) {
        if (tex) gl.deleteTexture(tex);
        if (fbo) gl.deleteFramebuffer(fbo);
        gl.bindFramebuffer(gl.FRAMEBUFFER, null);
        gl.bindRenderbuffer(gl.RENDERBUFFER, null);
        this.releaseTargets();
        return false;
      }
      lvl.fbo = fbo;
      lvl.tex = tex;
      lvl.width = w;
      lvl.height = h;

      gl.bindFramebuffer(gl.FRAMEBUFFER, fbo);
      gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, tex, 0);
      if (i === 0) {
        gl.bindRenderbuffer(gl.RENDERBUFFER, this.bloomDepthRb);
        gl.renderbufferStorage(gl.RENDERBUFFER, gl.DEPTH_COMPONENT24, w, h);
        gl.framebufferRenderbuffer(
          gl.FRAMEBUFFER,
          gl.DEPTH_ATTACHMENT,
          gl.RENDERBUFFER,
          this.bloomDepthRb
        );
      }
      if (gl.checkFramebufferStatus(gl.FRAMEBUFFER) !== gl.FRAMEBUFFER_COMPLETE) {
        gl.bindFramebuffer(gl.FRAMEBUFFER, null);
        gl.bindRenderbuffer(gl.RENDERBUFFER, null);
        this.releaseTargets();
        return false;
      }
    }

    // 3. Half-Res Scratch Target (Classic Gaussian ping-pong & combined HDR bloom output)
    const w0 = this.levels[0].width;
    const h0 = this.levels[0].height;
    this.classicScratchTex = createColorTex(w0, h0);
    this.classicScratchFbo = gl.createFramebuffer();
    if (!this.classicScratchTex || !this.classicScratchFbo) {
      gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      gl.bindRenderbuffer(gl.RENDERBUFFER, null);
      this.releaseTargets();
      return false;
    }
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.classicScratchFbo);
    gl.framebufferTexture2D(
      gl.FRAMEBUFFER,
      gl.COLOR_ATTACHMENT0,
      gl.TEXTURE_2D,
      this.classicScratchTex,
      0
    );
    if (gl.checkFramebufferStatus(gl.FRAMEBUFFER) !== gl.FRAMEBUFFER_COMPLETE) {
      gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      gl.bindRenderbuffer(gl.RENDERBUFFER, null);
      this.releaseTargets();
      return false;
    }

    // 4. Quarter-Res Anamorphic Horizontal Streak Target
    const w1 = this.levels[1].width;
    const h1 = this.levels[1].height;
    this.streakTex = createColorTex(w1, h1);
    this.streakFbo = gl.createFramebuffer();
    if (!this.streakTex || !this.streakFbo) {
      gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      gl.bindRenderbuffer(gl.RENDERBUFFER, null);
      this.releaseTargets();
      return false;
    }
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.streakFbo);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, this.streakTex, 0);
    const streakOk = gl.checkFramebufferStatus(gl.FRAMEBUFFER) === gl.FRAMEBUFFER_COMPLETE;

    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.bindRenderbuffer(gl.RENDERBUFFER, null);

    if (!streakOk) {
      this.releaseTargets();
      return false;
    }
    return true;
  }

  /** Bind full-resolution HDR scene framebuffer (`sceneFbo`) for main scene passes. */
  beginSceneHdr(): boolean {
    if (!this.ready || !this.sceneFbo) {
      return false;
    }
    const gl = this.gl;
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.sceneFbo);
    gl.viewport(0, 0, this.mainWidth, this.mainHeight);
    return true;
  }

  /** Bind half-res `levels[0]` and clear color + depth for emissive bloom extraction. */
  beginExtraction(): boolean {
    const lvl0 = this.levels[0];
    if (!this.ready || !lvl0.fbo) {
      return false;
    }
    const gl = this.gl;
    gl.bindFramebuffer(gl.FRAMEBUFFER, lvl0.fbo);
    gl.viewport(0, 0, lvl0.width, lvl0.height);
    gl.clearColor(0, 0, 0, 0);
    gl.clearDepth(1.0);
    gl.depthMask(true);
    gl.colorMask(true, true, true, true);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    return true;
  }

  /**
   * Classic Path (`hdrFilmicBloom === false`):
   * Run exact 2-iteration separable 9-tap Gaussian blur (`levels[0] <-> classicScratch`)
   * and additively composite onto the main default framebuffer `null`.
   */
  blurAndComposite(mainWidthPx: number, mainHeightPx: number, intensity = 0.85): void {
    const lvl0 = this.levels[0];
    if (
      !this.ready ||
      !lvl0.fbo ||
      !lvl0.tex ||
      !this.classicScratchFbo ||
      !this.classicScratchTex
    ) {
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

    for (let pass = 0; pass < 2; pass++) {
      const spread = pass === 0 ? 1.0 : 2.0;
      // Horizontal pass: levels[0] -> classicScratch
      gl.bindFramebuffer(gl.FRAMEBUFFER, this.classicScratchFbo);
      gl.viewport(0, 0, lvl0.width, lvl0.height);
      gl.bindTexture(gl.TEXTURE_2D, lvl0.tex);
      gl.uniform2f(this.blurStepLoc, spread / lvl0.width, 0);
      gl.drawArrays(gl.TRIANGLES, 0, 3);

      // Vertical pass: classicScratch -> levels[0]
      gl.bindFramebuffer(gl.FRAMEBUFFER, lvl0.fbo);
      gl.viewport(0, 0, lvl0.width, lvl0.height);
      gl.bindTexture(gl.TEXTURE_2D, this.classicScratchTex);
      gl.uniform2f(this.blurStepLoc, 0, spread / lvl0.height);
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
    gl.bindTexture(gl.TEXTURE_2D, lvl0.tex);
    gl.drawArrays(gl.TRIANGLES, 0, 3);

    gl.bindTexture(gl.TEXTURE_2D, null);
    gl.bindVertexArray(null);
  }

  /**
   * HDR Filmic Path (`hdrFilmicBloom === true`):
   *   1. When `opts.bloomEnabled`: runs 4-level Dual-Kawase downsample (`0->1->2->3`),
   *      optional `1/4`-res horizontal anamorphic streak (`levels[1] -> streakFbo`),
   *      and weighted additive Dual-Kawase upsample (`3->2->1`, plus tight phosphor `0`
   *      + wide pyramid `1` -> `classicScratchFbo`).
   *   2. Composites `sceneTex + bloom + anamorphic + aerialHaze` onto default
   *      framebuffer `null` through the configurable AgX-inspired filmic HDR tone mapper.
   */
  composeHdrFilmic(
    mainWidthPx: number,
    mainHeightPx: number,
    opts: Readonly<HdrFilmicCompositeOptions>
  ): void {
    const lvl0 = this.levels[0];
    const lvl1 = this.levels[1];
    const lvl2 = this.levels[2];
    const lvl3 = this.levels[3];
    if (
      !this.ready ||
      !this.sceneTex ||
      !this.classicScratchFbo ||
      !this.classicScratchTex ||
      !this.streakFbo ||
      !this.streakTex ||
      !lvl0.tex ||
      !lvl1.fbo ||
      !lvl1.tex ||
      !lvl2.fbo ||
      !lvl2.tex ||
      !lvl3.fbo ||
      !lvl3.tex
    ) {
      return;
    }

    const gl = this.gl;
    gl.disable(gl.DEPTH_TEST);
    gl.depthMask(false);
    gl.disable(gl.CULL_FACE);
    gl.colorMask(true, true, true, true);
    gl.disable(gl.BLEND);
    gl.bindVertexArray(this.emptyVao);
    gl.activeTexture(gl.TEXTURE0);

    const bloomActive = opts.bloomEnabled && opts.bloomIntensity > 0.001;
    const anamorphicEnabled = opts.anamorphicEnabled ?? true;
    const anamorphicActive = bloomActive && anamorphicEnabled && opts.anamorphicIntensity > 0.01;
    const agxDesat = Math.max(0, Math.min(1, opts.agxDesaturation ?? 1.0));
    const agxKnee = Math.max(0.5, Math.min(0.99, opts.agxShoulderKnee ?? 0.82));

    if (bloomActive) {
      // 1. 4-Level Dual-Kawase Downsample: 1/2 -> 1/4 -> 1/8 -> 1/16
      gl.useProgram(this.kawaseDownProg);
      gl.uniform1i(this.kdTexLoc, 0);
      gl.uniform1f(this.kdOffsetLoc, 1.0);
      for (let i = 0; i < PYRAMID_LEVEL_COUNT - 1; i++) {
        const src = this.levels[i];
        const dst = this.levels[i + 1];
        if (!src || !dst) {
          continue;
        }
        gl.bindFramebuffer(gl.FRAMEBUFFER, dst.fbo);
        gl.viewport(0, 0, dst.width, dst.height);
        gl.bindTexture(gl.TEXTURE_2D, src.tex);
        gl.uniform2f(this.kdHalfPixelLoc, 0.5 / dst.width, 0.5 / dst.height);
        gl.drawArrays(gl.TRIANGLES, 0, 3);
      }

      // 2. Subtle Horizontal Anamorphic Optical Streak on extreme-energy cores (1/4 res)
      if (anamorphicActive) {
        gl.useProgram(this.anamorphicProg);
        gl.uniform1i(this.anaTexLoc, 0);
        gl.bindFramebuffer(gl.FRAMEBUFFER, this.streakFbo);
        gl.viewport(0, 0, lvl1.width, lvl1.height);
        gl.bindTexture(gl.TEXTURE_2D, lvl1.tex);
        gl.uniform2f(this.anaStepLoc, 2.2 / lvl1.width, 0);
        gl.drawArrays(gl.TRIANGLES, 0, 3);
      }

      // 3. Weighted Additive Dual-Kawase Upsample: 1/16 -> 1/8 -> 1/4, then tight 1/2 + pyramid -> scratch
      gl.useProgram(this.kawaseUpProg);
      gl.uniform1i(this.kuTexLoc, 0);

      gl.enable(gl.BLEND);
      gl.blendFunc(gl.ONE, gl.ONE);

      // 3 -> 2
      gl.bindFramebuffer(gl.FRAMEBUFFER, lvl2.fbo);
      gl.viewport(0, 0, lvl2.width, lvl2.height);
      gl.bindTexture(gl.TEXTURE_2D, lvl3.tex);
      gl.uniform2f(this.kuHalfPixelLoc, 0.5 / lvl2.width, 0.5 / lvl2.height);
      gl.uniform1f(this.kuOffsetLoc, 1.0);
      gl.uniform1f(this.kuWeightLoc, 0.55);
      gl.drawArrays(gl.TRIANGLES, 0, 3);

      // 2 -> 1
      gl.bindFramebuffer(gl.FRAMEBUFFER, lvl1.fbo);
      gl.viewport(0, 0, lvl1.width, lvl1.height);
      gl.bindTexture(gl.TEXTURE_2D, lvl2.tex);
      gl.uniform2f(this.kuHalfPixelLoc, 0.5 / lvl1.width, 0.5 / lvl1.height);
      gl.uniform1f(this.kuOffsetLoc, 1.0);
      gl.uniform1f(this.kuWeightLoc, 0.62);
      gl.drawArrays(gl.TRIANGLES, 0, 3);

      // Tight vector phosphor halo: levels[0] -> classicScratchFbo (overwrite)
      gl.disable(gl.BLEND);
      gl.bindFramebuffer(gl.FRAMEBUFFER, this.classicScratchFbo);
      gl.viewport(0, 0, lvl0.width, lvl0.height);
      gl.bindTexture(gl.TEXTURE_2D, lvl0.tex);
      gl.uniform2f(this.kuHalfPixelLoc, 0.5 / lvl0.width, 0.5 / lvl0.height);
      gl.uniform1f(this.kuOffsetLoc, 0.45);
      gl.uniform1f(this.kuWeightLoc, 0.42);
      gl.drawArrays(gl.TRIANGLES, 0, 3);

      // Add silky multi-octave wide optical pyramid: levels[1] -> classicScratchFbo (additive)
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.ONE, gl.ONE);
      gl.bindTexture(gl.TEXTURE_2D, lvl1.tex);
      gl.uniform2f(this.kuHalfPixelLoc, 0.5 / lvl0.width, 0.5 / lvl0.height);
      gl.uniform1f(this.kuOffsetLoc, 1.0);
      gl.uniform1f(this.kuWeightLoc, 0.36);
      gl.drawArrays(gl.TRIANGLES, 0, 3);
    }

    // 4. Configurable AgX-Inspired Filmic HDR Composite onto default framebuffer `null`
    gl.disable(gl.BLEND);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, mainWidthPx, mainHeightPx);

    gl.useProgram(this.hdrCompositeProg);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, this.sceneTex);
    gl.uniform1i(this.hcSceneTexLoc, 0);

    gl.activeTexture(gl.TEXTURE0 + 1);
    gl.bindTexture(gl.TEXTURE_2D, this.classicScratchTex);
    gl.uniform1i(this.hcBloomTexLoc, 1);

    gl.activeTexture(gl.TEXTURE0 + 2);
    gl.bindTexture(gl.TEXTURE_2D, this.streakTex);
    gl.uniform1i(this.hcAnamorphicTexLoc, 2);

    gl.uniform1f(this.hcBloomEnabledLoc, bloomActive ? 1.0 : 0.0);
    gl.uniform1f(this.hcBloomIntensityLoc, bloomActive ? opts.bloomIntensity : 0.0);
    gl.uniform1f(this.hcAnamorphicIntensityLoc, anamorphicActive ? opts.anamorphicIntensity : 0.0);
    gl.uniform1f(this.hcAerialHazeLoc, Math.max(0, Math.min(1, opts.aerialHazeIntensity)));
    gl.uniform3f(this.hcAerialColorLoc, opts.aerialColorR, opts.aerialColorG, opts.aerialColorB);
    gl.uniform1f(this.hcAgxDesatLoc, agxDesat);
    gl.uniform1f(this.hcAgxKneeLoc, agxKnee);

    gl.drawArrays(gl.TRIANGLES, 0, 3);

    gl.activeTexture(gl.TEXTURE0 + 2);
    gl.bindTexture(gl.TEXTURE_2D, null);
    gl.activeTexture(gl.TEXTURE0 + 1);
    gl.bindTexture(gl.TEXTURE_2D, null);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, null);
    gl.bindVertexArray(null);
  }

  private releaseTargets(): void {
    const gl = this.gl;
    if (this.sceneFbo) gl.deleteFramebuffer(this.sceneFbo);
    if (this.sceneTex) gl.deleteTexture(this.sceneTex);
    if (this.sceneDepthRb) gl.deleteRenderbuffer(this.sceneDepthRb);
    this.sceneFbo = null;
    this.sceneTex = null;
    this.sceneDepthRb = null;

    for (let i = 0; i < PYRAMID_LEVEL_COUNT; i++) {
      const lvl = this.levels[i];
      if (!lvl) {
        continue;
      }
      if (lvl.fbo) gl.deleteFramebuffer(lvl.fbo);
      if (lvl.tex) gl.deleteTexture(lvl.tex);
      lvl.fbo = null;
      lvl.tex = null;
      lvl.width = 0;
      lvl.height = 0;
    }
    if (this.bloomDepthRb) gl.deleteRenderbuffer(this.bloomDepthRb);
    this.bloomDepthRb = null;

    if (this.classicScratchFbo) gl.deleteFramebuffer(this.classicScratchFbo);
    if (this.classicScratchTex) gl.deleteTexture(this.classicScratchTex);
    this.classicScratchFbo = null;
    this.classicScratchTex = null;

    if (this.streakFbo) gl.deleteFramebuffer(this.streakFbo);
    if (this.streakTex) gl.deleteTexture(this.streakTex);
    this.streakFbo = null;
    this.streakTex = null;

    this.mainWidth = 0;
    this.mainHeight = 0;
    this.usingHalfFloat = false;
    this.ready = false;
  }

  dispose(): void {
    this.releaseTargets();
    const gl = this.gl;
    gl.deleteProgram(this.blurProg);
    gl.deleteProgram(this.compositeProg);
    gl.deleteProgram(this.kawaseDownProg);
    gl.deleteProgram(this.kawaseUpProg);
    gl.deleteProgram(this.anamorphicProg);
    gl.deleteProgram(this.hdrCompositeProg);
    gl.deleteVertexArray(this.emptyVao);
  }
}
