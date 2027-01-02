/**
 * `VectorCanvas` facade owning WebGL2 context creation, DPR-aware backing-store
 * resizing, `webglcontextlost` / `webglcontextrestored` lifecycle management,
 * `VectorLinePipeline`, `VectorFillPipeline`, and `BloomPipeline` frame
 * lifecycle (`beginScene`, `beginBloom`, `endFrame`) with clean `dispose()`.
 *
 * Gracefully degrades to a safe no-op instance when WebGL2 is unavailable.
 */

import {
  BloomPipeline,
  createHdrCompositeOptions,
  type HdrFilmicCompositeOptions,
} from "./bloomPipeline";
import { VectorFillPipeline, VectorLinePipeline } from "./linePipeline";
import { hexToRgba, type Rgba } from "./types";

const DEFAULT_CLEAR_COLOR: Rgba = hexToRgba("#05070b", 1.0);

/** Configuration options for `VectorCanvas` / `createVectorCanvas`. */
export interface VectorCanvasOptions {
  /** Default clear color used by `beginScene()` (defaults to `#05070b`). */
  readonly clearColor?: Rgba;
  /** Request WebGL2 MSAA antialiasing on the default framebuffer (default `true`). */
  readonly antialias?: boolean;
  /** Request an alpha channel on the default framebuffer (default `false`). */
  readonly alpha?: boolean;
  /** Request a depth buffer on the default framebuffer (default `true`). */
  readonly depth?: boolean;
  /** Upper bound for devicePixelRatio scaling (default `3`). */
  readonly maxDpr?: number;
  /** Enable full-scene RGBA16F HDR + Dual-Kawase bloom + AgX composite (default `true`). */
  readonly hdrFilmicBloom?: boolean;
  /**
   * Default bloom/filmic composite preset (`"2d"` or `"3d"`, default `"2d"`
   * which sets `anamorphicEnabled: false`).
   */
  readonly preset?: "2d" | "3d";
  /** Partial overrides applied on top of the selected composite preset. */
  readonly compositeOptions?: Partial<HdrFilmicCompositeOptions>;
  /** Invoked when the underlying WebGL2 context is lost. */
  readonly onContextLost?: () => void;
  /** Invoked after the WebGL2 context is restored and internal GPU pipelines are rebuilt. */
  readonly onContextRestored?: (canvas: VectorCanvas) => void;
}

/**
 * Facade managing a WebGL2 canvas, DPR sizing, context-loss recovery, and the
 * `VectorLinePipeline` + `VectorFillPipeline` + `BloomPipeline` frame lifecycle.
 */
export class VectorCanvas {
  readonly canvas: HTMLCanvasElement;
  readonly gl: WebGL2RenderingContext | null;

  private readonly clearColorDefault: Rgba;
  private readonly hasDepthBuffer: boolean;
  private readonly maxDpr: number;
  private readonly onContextLostCb: (() => void) | undefined;
  private readonly onContextRestoredCb: ((canvas: VectorCanvas) => void) | undefined;

  private hdrFilmicBloom: boolean;
  private compositeOpts: HdrFilmicCompositeOptions;
  private readonly frameCompositeOpts: HdrFilmicCompositeOptions;

  private _linePipeline: VectorLinePipeline | null = null;
  private _fillPipeline: VectorFillPipeline | null = null;
  private _bloomPipeline: BloomPipeline | null = null;

  private _cssWidth = 1;
  private _cssHeight = 1;
  private _dpr = 1;
  private _fbWidth = 1;
  private _fbHeight = 1;

  private _contextLost = false;
  private _disposed = false;
  private inHdrScene = false;
  private bloomExtracted = false;

  private readonly handleContextLost: (event: Event) => void;
  private readonly handleContextRestored: () => void;

  constructor(canvas: HTMLCanvasElement, options: VectorCanvasOptions = {}) {
    this.canvas = canvas;
    this.clearColorDefault = options.clearColor ?? DEFAULT_CLEAR_COLOR;
    this.hasDepthBuffer = options.depth ?? true;
    this.maxDpr =
      options.maxDpr !== undefined && Number.isFinite(options.maxDpr) && options.maxDpr >= 1
        ? options.maxDpr
        : 3;
    this.hdrFilmicBloom = options.hdrFilmicBloom ?? true;
    this.compositeOpts = createHdrCompositeOptions(
      options.compositeOptions,
      options.preset ?? "2d"
    );
    this.frameCompositeOpts = { ...this.compositeOpts };
    this.onContextLostCb = options.onContextLost;
    this.onContextRestoredCb = options.onContextRestored;

    this._cssWidth = Math.max(1, Math.floor(canvas.clientWidth || canvas.width || 1));
    this._cssHeight = Math.max(1, Math.floor(canvas.clientHeight || canvas.height || 1));
    this._dpr = 1;
    this._fbWidth = Math.max(1, Math.round(this._cssWidth * this._dpr));
    this._fbHeight = Math.max(1, Math.round(this._cssHeight * this._dpr));
    if (canvas.width !== this._fbWidth || canvas.height !== this._fbHeight) {
      canvas.width = this._fbWidth;
      canvas.height = this._fbHeight;
    }

    const gl = canvas.getContext("webgl2", {
      antialias: options.antialias ?? true,
      alpha: options.alpha ?? false,
      depth: this.hasDepthBuffer,
      stencil: false,
      powerPreference: "high-performance",
      preserveDrawingBuffer: false,
    });
    this.gl = gl;

    if (gl) {
      this.initPipelines(gl);
    }

    this.handleContextLost = (event: Event): void => {
      event.preventDefault();
      this._contextLost = true;
      this.inHdrScene = false;
      this.bloomExtracted = false;
      this._linePipeline = null;
      this._fillPipeline = null;
      this._bloomPipeline = null;
      this.onContextLostCb?.();
    };

    this.handleContextRestored = (): void => {
      if (this._disposed || !this.gl) {
        return;
      }
      this._contextLost = false;
      this.initPipelines(this.gl);
      this.onContextRestoredCb?.(this);
    };

    canvas.addEventListener("webglcontextlost", this.handleContextLost);
    canvas.addEventListener("webglcontextrestored", this.handleContextRestored);
  }

  private initPipelines(gl: WebGL2RenderingContext): void {
    const linePipeline = new VectorLinePipeline(gl);
    const fillPipeline = new VectorFillPipeline(gl);
    const bloomPipeline = new BloomPipeline(gl);
    bloomPipeline.resize(this._fbWidth, this._fbHeight);
    this._linePipeline = linePipeline;
    this._fillPipeline = fillPipeline;
    this._bloomPipeline = bloomPipeline;
  }

  /** Whether a WebGL2 context was acquired successfully. */
  get isSupported(): boolean {
    return this.gl !== null;
  }

  /** Whether the WebGL2 context is currently lost. */
  get isContextLost(): boolean {
    return this._contextLost || Boolean(this.gl?.isContextLost());
  }

  /** Whether `dispose()` has been called. */
  get isDisposed(): boolean {
    return this._disposed;
  }

  get cssWidth(): number {
    return this._cssWidth;
  }

  get cssHeight(): number {
    return this._cssHeight;
  }

  get dpr(): number {
    return this._dpr;
  }

  get fbWidth(): number {
    return this._fbWidth;
  }

  get fbHeight(): number {
    return this._fbHeight;
  }

  get linePipeline(): VectorLinePipeline | null {
    return this._linePipeline;
  }

  get fillPipeline(): VectorFillPipeline | null {
    return this._fillPipeline;
  }

  get bloomPipeline(): BloomPipeline | null {
    return this._bloomPipeline;
  }

  /** Enable or disable the full-scene HDR + Dual-Kawase filmic path. */
  setHdrFilmicBloom(enabled: boolean): void {
    this.hdrFilmicBloom = enabled;
  }

  /** Update default composite options used by `endFrame()`. */
  setCompositeOptions(overrides: Partial<HdrFilmicCompositeOptions>): void {
    this.compositeOpts = { ...this.compositeOpts, ...overrides };
  }

  /** Inspect a shallow copy of the current default composite options. */
  getCompositeOptions(): HdrFilmicCompositeOptions {
    return { ...this.compositeOpts };
  }

  /** Resize the canvas backing store and internal bloom FBO targets for `(cssWidth, cssHeight, dpr)`. */
  resize(width: number, height: number, nextDpr = this._dpr): void {
    if (this._disposed) {
      return;
    }
    const safeW = Number.isFinite(width) && width > 0 ? width : this._cssWidth;
    const safeH = Number.isFinite(height) && height > 0 ? height : this._cssHeight;
    this._cssWidth = Math.max(1, Math.floor(safeW));
    this._cssHeight = Math.max(1, Math.floor(safeH));
    this._dpr = Math.max(1, Math.min(this.maxDpr, Number.isFinite(nextDpr) ? nextDpr : 1));
    this._fbWidth = Math.max(1, Math.round(this._cssWidth * this._dpr));
    this._fbHeight = Math.max(1, Math.round(this._cssHeight * this._dpr));

    if (this.canvas.width !== this._fbWidth || this.canvas.height !== this._fbHeight) {
      this.canvas.width = this._fbWidth;
      this.canvas.height = this._fbHeight;
    }
    if (this._bloomPipeline && !this.isContextLost) {
      this._bloomPipeline.resize(this._fbWidth, this._fbHeight);
    }
  }

  /**
   * Begin a new frame: bind the HDR scene FBO (or default framebuffer in classic
   * mode), configure viewport, and clear color (and depth when enabled).
   *
   * Returns `false` when WebGL2 is unavailable, context is lost, or disposed.
   */
  beginScene(clearColor: Rgba = this.clearColorDefault): boolean {
    if (this._disposed || !this.gl || !this._bloomPipeline || this.isContextLost) {
      this.inHdrScene = false;
      this.bloomExtracted = false;
      return false;
    }

    const gl = this.gl;
    this.bloomExtracted = false;
    this.inHdrScene = this.hdrFilmicBloom && this._bloomPipeline.beginSceneHdr();
    if (!this.inHdrScene) {
      gl.bindFramebuffer(gl.FRAMEBUFFER, null);
      gl.viewport(0, 0, this._fbWidth, this._fbHeight);
    }

    gl.colorMask(true, true, true, true);
    gl.clearColor(clearColor[0], clearColor[1], clearColor[2], clearColor[3]);
    if (this.hasDepthBuffer) {
      gl.depthMask(true);
      gl.clearDepth(1.0);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    } else {
      gl.clear(gl.COLOR_BUFFER_BIT);
    }
    return true;
  }

  /**
   * Begin the emissive bloom extraction pass (binds half-resolution `levels[0]`
   * and clears it to transparent black, setting additive blending `ONE, ONE`).
   *
   * Returns `false` if unavailable, context is lost, or bloom targets are not ready.
   */
  beginBloom(): boolean {
    if (this._disposed || !this.gl || !this._bloomPipeline || this.isContextLost) {
      return false;
    }
    if (!this._bloomPipeline.beginExtraction()) {
      return false;
    }
    const gl = this.gl;
    this.bloomExtracted = true;
    gl.disable(gl.DEPTH_TEST);
    gl.depthMask(false);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE);
    return true;
  }

  /**
   * Finish the frame by running Dual-Kawase + AgX HDR filmic composite (when
   * `beginScene()` rendered into the HDR target) or classic Gaussian bloom
   * composite (when `beginBloom()` ran in classic mode) onto framebuffer `null`.
   */
  endFrame(overrides?: Partial<HdrFilmicCompositeOptions>): void {
    if (this._disposed || !this.gl || !this._bloomPipeline || this.isContextLost) {
      this.inHdrScene = false;
      this.bloomExtracted = false;
      return;
    }

    const gl = this.gl;
    const base = this.compositeOpts;
    const dst = this.frameCompositeOpts;
    dst.bloomEnabled = this.bloomExtracted && (overrides?.bloomEnabled ?? base.bloomEnabled);
    dst.bloomIntensity = overrides?.bloomIntensity ?? base.bloomIntensity;
    dst.anamorphicEnabled = overrides?.anamorphicEnabled ?? base.anamorphicEnabled;
    dst.anamorphicIntensity = overrides?.anamorphicIntensity ?? base.anamorphicIntensity;
    dst.aerialHazeIntensity = overrides?.aerialHazeIntensity ?? base.aerialHazeIntensity;
    dst.aerialColorR = overrides?.aerialColorR ?? base.aerialColorR;
    dst.aerialColorG = overrides?.aerialColorG ?? base.aerialColorG;
    dst.aerialColorB = overrides?.aerialColorB ?? base.aerialColorB;
    dst.agxDesaturation = overrides?.agxDesaturation ?? base.agxDesaturation;
    dst.agxShoulderKnee = overrides?.agxShoulderKnee ?? base.agxShoulderKnee;

    if (this.inHdrScene) {
      this._bloomPipeline.composeHdrFilmic(this._fbWidth, this._fbHeight, dst);
    } else if (this.bloomExtracted && dst.bloomEnabled) {
      this._bloomPipeline.blurAndComposite(this._fbWidth, this._fbHeight, dst.bloomIntensity);
    }

    gl.depthMask(true);
    gl.disable(gl.BLEND);
    this.inHdrScene = false;
    this.bloomExtracted = false;
  }

  /** Release all GPU resources and detach canvas lifecycle listeners (idempotent). */
  dispose(): void {
    if (this._disposed) {
      return;
    }
    this._disposed = true;
    this.canvas.removeEventListener("webglcontextlost", this.handleContextLost);
    this.canvas.removeEventListener("webglcontextrestored", this.handleContextRestored);

    this._bloomPipeline?.dispose();
    this._fillPipeline?.dispose();
    this._linePipeline?.dispose();
    this._bloomPipeline = null;
    this._fillPipeline = null;
    this._linePipeline = null;
    this.inHdrScene = false;
    this.bloomExtracted = false;
  }
}

/** Factory helper constructing a `VectorCanvas` bound to `canvas`. */
export function createVectorCanvas(
  canvas: HTMLCanvasElement,
  options?: VectorCanvasOptions
): VectorCanvas {
  return new VectorCanvas(canvas, options);
}
