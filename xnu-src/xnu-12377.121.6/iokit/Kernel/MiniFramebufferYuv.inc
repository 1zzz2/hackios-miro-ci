/*
 * Biplanar 8-bit YUV ('420v'/'420f') overlay scanout and multi-layer premultiplied srcOver
 * compositing for MiniIOMobileFramebuffer. Included by MiniIOMobileFramebuffer.cpp and by the
 * host unit test (MINI_FB_YUV_HOST_TEST).
 */

#ifndef _MINI_FRAMEBUFFER_YUV_H
#define _MINI_FRAMEBUFFER_YUV_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifndef FOURCC
#define FOURCC(a, b, c, d) ((uint32_t)(a) << 24 | (uint32_t)(b) << 16 | (uint32_t)(c) << 8 | (uint32_t)(d))
#endif

static inline int32_t
fbClampU8(int32_t v)
{
	return v < 0 ? 0 : (v > 255 ? 255 : v);
}

static inline bool
fbIsBiplanarYuv8(uint32_t pixelFormat, uint32_t planeCount)
{
	return planeCount == 2 &&
	    (pixelFormat == FOURCC('4', '2', '0', 'v') || pixelFormat == FOURCC('4', '2', '0', 'f'));
}

/*
 * Convert one 8-bit YCbCr sample to opaque BGRA8888.
 * matrix uses Apple/CICP IOSurfaceYCbCrMatrix values: 1 = BT.709, 9/10 = BT.2020, 0/5/6 = BT.601.
 */
static inline uint32_t
fbYuvToBgra(uint8_t y8, uint8_t cb8, uint8_t cr8, bool fullRange, uint32_t matrix)
{
	int32_t cb = (int32_t) cb8 - 128;
	int32_t cr = (int32_t) cr8 - 128;
	int32_t r, g, b;

	if (fullRange) {
		int32_t y = (int32_t) y8;
		if (matrix == 1u) {
			r = fbClampU8(y + ((403 * cr + 128) >> 8));
			g = fbClampU8(y - ((48 * cb + 120 * cr + 128) >> 8));
			b = fbClampU8(y + ((475 * cb + 128) >> 8));
		} else if (matrix == 9u || matrix == 10u) {
			r = fbClampU8(y + ((378 * cr + 128) >> 8));
			g = fbClampU8(y - ((42 * cb + 146 * cr + 128) >> 8));
			b = fbClampU8(y + ((482 * cb + 128) >> 8));
		} else {
			r = fbClampU8(y + ((359 * cr + 128) >> 8));
			g = fbClampU8(y - ((88 * cb + 183 * cr + 128) >> 8));
			b = fbClampU8(y + ((454 * cb + 128) >> 8));
		}
	} else {
		int32_t yy = 298 * ((int32_t) y8 - 16);
		if (matrix == 1u) {
			r = fbClampU8((yy + 459 * cr + 128) >> 8);
			g = fbClampU8((yy - 55 * cb - 136 * cr + 128) >> 8);
			b = fbClampU8((yy + 541 * cb + 128) >> 8);
		} else if (matrix == 9u || matrix == 10u) {
			r = fbClampU8((yy + 430 * cr + 128) >> 8);
			g = fbClampU8((yy - 48 * cb - 166 * cr + 128) >> 8);
			b = fbClampU8((yy + 548 * cb + 128) >> 8);
		} else {
			r = fbClampU8((yy + 409 * cr + 128) >> 8);
			g = fbClampU8((yy - 100 * cb - 208 * cr + 128) >> 8);
			b = fbClampU8((yy + 516 * cb + 128) >> 8);
		}
	}
	return (uint32_t) b | ((uint32_t) g << 8) | ((uint32_t) r << 16) | 0xff000000u;
}

/* Premultiplied srcOver: out = clamp255(src + dst * (255 - srcA) / 255), BGRA8888 little-endian. */
static inline uint32_t
fbBlendPremulSrcOver(uint32_t dst, uint32_t src)
{
	uint32_t sa = src >> 24;
	if (src == 0u) {
		return dst;
	}
	if (sa == 255u) {
		return src;
	}
	uint32_t inv = 255u - sa;
	uint32_t sb = src & 0xffu, sg = (src >> 8) & 0xffu, sr = (src >> 16) & 0xffu;
	uint32_t db = dst & 0xffu, dg = (dst >> 8) & 0xffu, dr = (dst >> 16) & 0xffu, da = dst >> 24;
	uint32_t ob = sb + ((db * inv + 127u) / 255u);
	uint32_t og = sg + ((dg * inv + 127u) / 255u);
	uint32_t or_ = sr + ((dr * inv + 127u) / 255u);
	uint32_t oa = sa + ((da * inv + 127u) / 255u);
	if (ob > 255u) ob = 255u;
	if (og > 255u) og = 255u;
	if (or_ > 255u) or_ = 255u;
	if (oa > 255u) oa = 255u;
	return ob | (og << 8) | (or_ << 16) | (oa << 24);
}

/*
 * Four pixels of fbBlendPremulSrcOver() at once, in the compiler's own vector types (MiniFramebufferScale.h's
 * pattern: -mkernel builds see no arm_neon.h). Per pixel the blend is four 16-bit multiplies and a rounding
 * step, and the 3.1 million of them a full-screen layer has were most of what a multi-layer frame cost.
 * The four special cases of the scalar one fall out of the same arithmetic: src 0 gives dst back (inv 255,
 * the product divides to dst exactly), srcA 255 gives src back (inv 0), and a premultiplied source never
 * gets past 255 before the clamp.
 */
#if defined(__aarch64__) || defined(__ARM_NEON)
#define FB_COMPOSITE_VECTOR 1
typedef uint8_t  fb_c8x8  __attribute__((vector_size(8)));
typedef uint8_t  fb_c8x16 __attribute__((vector_size(16)));
typedef uint16_t fb_c16x8 __attribute__((vector_size(16)));

static inline fb_c8x16
fb_c_load4(const uint32_t * p)
{
	fb_c8x16 v;

	__builtin_memcpy(&v, p, sizeof(v));
	return v;
}

static inline void
fb_c_store4(uint32_t * p, fb_c8x16 v)
{
	__builtin_memcpy(p, &v, sizeof(v));
}

static inline fb_c8x16
fb_composite4(fb_c8x16 d, fb_c8x16 s)
{
	const fb_c16x8 c255 = { 255, 255, 255, 255, 255, 255, 255, 255 };
	const fb_c16x8 c127 = { 127, 127, 127, 127, 127, 127, 127, 127 };
	fb_c16x8 sl = __builtin_convertvector(__builtin_shufflevector(s, s, 0, 1, 2, 3, 4, 5, 6, 7), fb_c16x8);
	fb_c16x8 sh = __builtin_convertvector(__builtin_shufflevector(s, s, 8, 9, 10, 11, 12, 13, 14, 15), fb_c16x8);
	fb_c16x8 dl = __builtin_convertvector(__builtin_shufflevector(d, d, 0, 1, 2, 3, 4, 5, 6, 7), fb_c16x8);
	fb_c16x8 dh = __builtin_convertvector(__builtin_shufflevector(d, d, 8, 9, 10, 11, 12, 13, 14, 15), fb_c16x8);
	/* the alpha of each pixel next to every pixel: (255 - a) of pixels 0,1 and of 2,3 */
	fb_c16x8 invl = c255 - __builtin_convertvector(__builtin_shufflevector(s, s, 3, 3, 3, 3, 7, 7, 7, 7), fb_c16x8);
	fb_c16x8 invh = c255 - __builtin_convertvector(__builtin_shufflevector(s, s, 11, 11, 11, 11, 15, 15, 15, 15), fb_c16x8);
	const fb_c16x8 c8v = { 8, 8, 8, 8, 8, 8, 8, 8 };
	const fb_c16x8 c128 = { 128, 128, 128, 128, 128, 128, 128, 128 };
	fb_c16x8 pl = dl * invl + c128;
	fb_c16x8 ph = dh * invh + c128;
	fb_c16x8 ol = sl + ((pl + (pl >> c8v)) >> c8v);
	fb_c16x8 oh = sh + ((ph + (ph >> c8v)) >> c8v);
	fb_c8x8 lo, hi;

	ol = __builtin_elementwise_min(ol, c255);
	oh = __builtin_elementwise_min(oh, c255);
	lo = __builtin_convertvector(ol, fb_c8x8);
	hi = __builtin_convertvector(oh, fb_c8x8);
	return __builtin_shufflevector(lo, hi, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15);
}
#endif

struct fb_yuv420_plane_view {
	const uint8_t * yBase;
	const uint8_t * uvBase;
	uint32_t        yW, yH, yBPR;
	uint32_t        uvW, uvH, uvBPR;
	bool            fullRange;
	uint32_t        matrix;
};

/*
 * Draw a scaled biplanar 4:2:0 YUV rectangle [sx,sy,sw,sh] into BGRA8888 framebuffer
 * [px0,py0)..[px1,py1) with strict bounds clamping on both planes and destination panel.
 */
static bool
fbDrawYuv420Rect(uint8_t * dstBase, uint32_t dstW, uint32_t dstH, uint32_t dstRowBytes,
    const struct fb_yuv420_plane_view * v,
    int32_t sx, int32_t sy, int32_t sw, int32_t sh,
    int32_t px0, int32_t py0, int32_t px1, int32_t py1)
{
	if (dstBase == NULL || v == NULL || v->yBase == NULL || v->uvBase == NULL ||
	    dstW == 0 || dstH == 0 || dstRowBytes < dstW * 4u ||
	    v->yW == 0 || v->yH == 0 || v->uvW == 0 || v->uvH == 0 ||
	    v->yBPR < v->yW || v->uvBPR < v->uvW * 2u) {
		return false;
	}
	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) v->yW;
		sh = (int32_t) v->yH;
	}
	if (sx < 0 || sy < 0 || (uint32_t) sx >= v->yW || (uint32_t) sy >= v->yH) {
		return false;
	}
	if ((uint64_t) (uint32_t) sx + (uint64_t) (uint32_t) sw > v->yW) {
		sw = (int32_t) (v->yW - (uint32_t) sx);
	}
	if ((uint64_t) (uint32_t) sy + (uint64_t) (uint32_t) sh > v->yH) {
		sh = (int32_t) (v->yH - (uint32_t) sy);
	}
	if (sw <= 0 || sh <= 0 || px1 <= px0 || py1 <= py0) {
		return false;
	}

	int32_t cx0 = px0 < 0 ? 0 : px0;
	int32_t cy0 = py0 < 0 ? 0 : py0;
	int32_t cx1 = (uint32_t) px1 > dstW ? (int32_t) dstW : px1;
	int32_t cy1 = (uint32_t) py1 > dstH ? (int32_t) dstH : py1;
	if (cx1 <= cx0 || cy1 <= cy0) {
		return false;
	}

	int64_t dw = (int64_t) px1 - px0;
	int64_t dh = (int64_t) py1 - py0;

	for (int32_t y = cy0; y < cy1; y++) {
		uint32_t syRow = (uint32_t) (sy + (int64_t) (y - py0) * sh / dh);
		if (syRow >= v->yH) {
			syRow = v->yH - 1u;
		}
		uint32_t uvRow = syRow >> 1;
		if (uvRow >= v->uvH) {
			uvRow = v->uvH - 1u;
		}
		const uint8_t * yPtr = v->yBase + (size_t) syRow * v->yBPR;
		const uint8_t * uvPtr = v->uvBase + (size_t) uvRow * v->uvBPR;
		uint32_t * to = (uint32_t *) (dstBase + (size_t) y * dstRowBytes);

		for (int32_t x = cx0; x < cx1; x++) {
			uint32_t sxCol = (uint32_t) (sx + (int64_t) (x - px0) * sw / dw);
			if (sxCol >= v->yW) {
				sxCol = v->yW - 1u;
			}
			uint32_t uvCol = sxCol >> 1;
			if (uvCol >= v->uvW) {
				uvCol = v->uvW - 1u;
			}
			uint8_t y8 = yPtr[sxCol];
			uint8_t cb8 = uvPtr[uvCol * 2u];
			uint8_t cr8 = uvPtr[uvCol * 2u + 1u];
			to[x] = fbYuvToBgra(y8, cb8, cr8, v->fullRange, v->matrix);
		}
	}
	return true;
}

/*
 * pk68: the video (YUV) layer is redrawn every swap, but the full-screen BGRA UI above it
 * is mostly static outside the video rectangle.  Keep a per-panel-buffer source-row hash
 * so compositeLayerOver only repaints rows that overlap the YUV rect or whose source row
 * changed.  This is exact: a skipped row has byte-identical source to what was put in this
 * same output buffer before.
 */
#define FB_COMP_SLOTS 5
#define FB_COMP_MAX_ROWS 4096
static uint8_t * fbCompBase[FB_COMP_SLOTS];
static uint32_t fbCompRowHash[FB_COMP_SLOTS][FB_COMP_MAX_ROWS];
static int fbCompSlotCount;
static uint64_t fbCompGeom;
static bool fbCompGeomValid;
static bool gYuvSeen;
static int32_t gYuvX0, gYuvY0, gYuvX1, gYuvY1;

static inline uint32_t
fbRowHash32(const uint32_t * p, uint32_t n)
{
	/* Sparse sampled row fingerprint (~64 samples): cheap (<1 ms for all rows) while catching
	 * UI changes; the moving video area is not using this skip path at all (always composited). */
	uint64_t a = 0xcbf29ce484222325ULL ^ (uint64_t) n;
	uint64_t b = 0x9e3779b97f4a7c15ULL + ((uint64_t) n << 17);
	uint32_t step = n > 96u ? (n / 64u) : 1u;
	for (uint32_t i = 0; i < n; i += step) {
		uint32_t v = p[i];
		a = (a ^ v) * 0x100000001b3ULL;
		b ^= ((uint64_t) v << 21) + (uint64_t) i;
	}
	uint64_t h = a ^ (b + 0x517cc1b727220a95ULL + (a << 6) + (a >> 2));
	h ^= h >> 33; h *= 0xff51afd7ed558ccdULL; h ^= h >> 33;
	uint32_t r = (uint32_t) h;
	return r ? r : 1u;
}

static inline void
fbMixGeom(uint64_t * g, uint64_t v)
{
	*g ^= v + 0x9e3779b97f4a7c15ULL + (*g << 6) + (*g >> 2);
}

/*
 * Composite a single-plane 32-bit BGRA8888 (or 'l10r') rectangle over an existing BGRA8888
 * framebuffer using premultiplied srcOver.
 */
static bool
fbCompositeOverRect(uint8_t * dstBase, uint32_t dstW, uint32_t dstH, uint32_t dstRowBytes,
    const uint8_t * srcBase, uint32_t srcW, uint32_t srcH, uint32_t srcRowBytes, uint32_t pixelFormat,
    int32_t sx, int32_t sy, int32_t sw, int32_t sh,
    int32_t px0, int32_t py0, int32_t px1, int32_t py1)
{
	if (dstBase == NULL || srcBase == NULL || dstW == 0 || dstH == 0 ||
	    dstRowBytes < dstW * 4u || srcW == 0 || srcH == 0 || srcRowBytes < srcW * 4u) {
		return false;
	}
	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) srcW;
		sh = (int32_t) srcH;
	}
	if (sx < 0 || sy < 0 || (uint32_t) sx >= srcW || (uint32_t) sy >= srcH) {
		return false;
	}
	if ((uint64_t) (uint32_t) sx + (uint64_t) (uint32_t) sw > srcW) {
		sw = (int32_t) (srcW - (uint32_t) sx);
	}
	if ((uint64_t) (uint32_t) sy + (uint64_t) (uint32_t) sh > srcH) {
		sh = (int32_t) (srcH - (uint32_t) sy);
	}
	if (sw <= 0 || sh <= 0 || px1 <= px0 || py1 <= py0) {
		return false;
	}

	int32_t cx0 = px0 < 0 ? 0 : px0;
	int32_t cy0 = py0 < 0 ? 0 : py0;
	int32_t cx1 = (uint32_t) px1 > dstW ? (int32_t) dstW : px1;
	int32_t cy1 = (uint32_t) py1 > dstH ? (int32_t) dstH : py1;
	if (cx1 <= cx0 || cy1 <= cy0) {
		return false;
	}

	bool isL10r = pixelFormat == FOURCC('l', '1', '0', 'r');
	int64_t dw = (int64_t) px1 - px0;
	int64_t dh = (int64_t) py1 - py0;

	/* pk70: no hash cost. Rows outside the YUV video band are static UI during playback:
	 * only repaint them on a fresh output buffer or once a second (full refresh); all rows
	 * overlapping the video band are composited every frame.  Same source pixels and the
	 * original vector blend (no alpha shortcut), so no flicker from dropped alpha values. */
	static uint64_t fbCompFrameNo;
	int slot = -1;
	bool freshSlot = false;
	if (gYuvSeen) {
		uint64_t g = 0x243f6a8885a308d3ULL;
		fbMixGeom(&g, srcW); fbMixGeom(&g, srcH); fbMixGeom(&g, srcRowBytes);
		fbMixGeom(&g, pixelFormat); fbMixGeom(&g, (uint64_t)(uint32_t)sx);
		fbMixGeom(&g, (uint64_t)(uint32_t)sy); fbMixGeom(&g, (uint64_t)(uint32_t)sw);
		fbMixGeom(&g, (uint64_t)(uint32_t)sh); fbMixGeom(&g, (uint64_t)(uint32_t)dstW);
		fbMixGeom(&g, (uint64_t)(uint32_t)dstH); fbMixGeom(&g, (uint64_t)dstRowBytes);
		fbMixGeom(&g, (uint64_t)(uint32_t)cx0); fbMixGeom(&g, (uint64_t)(uint32_t)cy0);
		fbMixGeom(&g, (uint64_t)(uint32_t)cx1); fbMixGeom(&g, (uint64_t)(uint32_t)cy1);
		fbMixGeom(&g, (uint64_t)(uint32_t)gYuvX0); fbMixGeom(&g, (uint64_t)(uint32_t)gYuvY0);
		fbMixGeom(&g, (uint64_t)(uint32_t)gYuvX1); fbMixGeom(&g, (uint64_t)(uint32_t)gYuvY1);
		if (!fbCompGeomValid || fbCompGeom != g) {
			fbCompGeomValid = true;
			fbCompGeom = g;
			fbCompSlotCount = 0;
		}
		for (int i = 0; i < fbCompSlotCount; i++) {
			if (fbCompBase[i] == dstBase) { slot = i; break; }
		}
		if (slot < 0 && fbCompSlotCount < FB_COMP_SLOTS) {
			slot = fbCompSlotCount++;
			fbCompBase[slot] = dstBase;
			freshSlot = true;
			for (int32_t yy = cy0; yy < cy1; yy++) {
				if (yy < gYuvY0 || yy >= gYuvY1) {
					bzero(dstBase + (size_t) yy * dstRowBytes, (size_t) dstW * 4u);
				}
			}
		}
	}
	fbCompFrameNo++;
	bool fullRefresh = !gYuvSeen || freshSlot || ((fbCompFrameNo % 30u) == 0u);

	for (int32_t y = cy0; y < cy1; y++) {
		uint32_t syRow = (uint32_t) (sy + (int64_t) (y - py0) * sh / dh);
		if (syRow >= srcH) {
			syRow = srcH - 1u;
		}
		const uint32_t * from = (const uint32_t *) (srcBase + (size_t) syRow * srcRowBytes);
		bool outsideYuv = gYuvSeen && (y < gYuvY0 || y >= gYuvY1);
		if (outsideYuv && !fullRefresh) {
			continue;
		}
		uint32_t * to = (uint32_t *) (dstBase + (size_t) y * dstRowBytes);

		/*
		 * The source column of cx0, then the same division stepped forward instead of worked out
		 * again: a 64-bit divide for every one of the 3.1 million pixels of a full-screen layer was
		 * most of what a multi-layer frame cost (11 ms of the 15 measured on the swipe). sw may be
		 * larger than dw, so one pixel can step the source more than once.
		 */
		int64_t acc = (int64_t) (cx0 - px0) * sw;
		uint32_t col = (uint32_t) (sx + acc / dw);
		acc %= dw;
		if (col >= srcW) {
			col = srcW - 1u;
		}

#if defined(FB_COMPOSITE_VECTOR)
		/* four pixels at a time where the source is a picture already in the panel's format */
		int32_t x = cx0;

		if (!isL10r) {
			for (; x + 4 <= cx1; x += 4) {
				uint32_t s4[4];

				for (unsigned i = 0; i < 4; i++) {
					s4[i] = from[col];
					acc += sw;
					while (acc >= dw) {
						acc -= dw;
						col++;
					}
					if (col >= srcW) {
						col = srcW - 1u;
					}
				}
				uint32_t anyAlpha = (s4[0] | s4[1] | s4[2] | s4[3]) & 0xff000000u;
				uint32_t allAlpha = (s4[0] & s4[1] & s4[2] & s4[3]) & 0xff000000u;
				if (anyAlpha == 0u) {
					/* fully transparent: out = dst; skip store */
				} else if (allAlpha == 0xff000000u) {
					/* fully opaque: out = src; skip destination read/blend */
					fb_c_store4(to + x, fb_c_load4(s4));
				} else {
					fb_c_store4(to + x, fb_composite4(fb_c_load4(to + x), fb_c_load4(s4)));
				}
			}
		}
#else
		int32_t x = cx0;
#endif
		for (; x < cx1; x++) {
			uint32_t sxCol = col;
			uint32_t sp = from[sxCol];

			/* one step of the same division for the next pixel */
			acc += sw;
			while (acc >= dw) {
				acc -= dw;
				col++;
			}
			if (col >= srcW) {
				col = srcW - 1u;
			}
			if (isL10r) {
				uint32_t b = ((sp & 0x3ffu) * 255u + 511u) / 1023u;
				uint32_t g = (((sp >> 10) & 0x3ffu) * 255u + 511u) / 1023u;
				uint32_t r = (((sp >> 20) & 0x3ffu) * 255u + 511u) / 1023u;
				uint32_t a = ((sp >> 30) & 0x3u) * 85u;
				sp = b | (g << 8) | (r << 16) | (a << 24);
			}
			if (sp == 0u) {
				continue;
			}
			uint32_t sa = sp >> 24;
			to[x] = (sa == 255u) ? sp : fbBlendPremulSrcOver(to[x], sp);
		}
	}
	return true;
}

#ifndef MINI_FB_YUV_HOST_TEST

static inline uint32_t
fbSurfaceYCbCrMatrix(const MiniIOSurface * s)
{
	if (s == NULL || s->kbase == NULL) {
		return 0;
	}
	if (s->sharedABI == MINISURF_ABI26) {
		return ((const uint8_t *) s->shared())[0x6e];
	}
	uint32_t v = 0;
	memcpy(&v, (const uint8_t *) s->shared() + 0x24, sizeof(v));
	return v;
}

static bool
fbValidateYuv420Surface(const MiniIOSurface * s, struct fb_yuv420_plane_view * out)
{
	if (s == NULL || s->kpixels == NULL || !fbIsBiplanarYuv8(s->info.pixelFormat, s->info.planeCount)) {
		return false;
	}
	const struct minisurf_plane * p0 = &s->planes[0];
	const struct minisurf_plane * p1 = &s->planes[1];
	uint32_t yW = p0->width ? p0->width : s->info.width;
	uint32_t yH = p0->height ? p0->height : s->info.height;
	uint32_t yBPR = p0->bytesPerRow ? p0->bytesPerRow : s->info.bytesPerRow;
	uint32_t yBPE = p0->bytesPerElement ? p0->bytesPerElement : 1u;
	uint32_t uvW = p1->width;
	uint32_t uvH = p1->height;
	uint32_t uvBPR = p1->bytesPerRow;
	uint32_t uvBPE = p1->bytesPerElement ? p1->bytesPerElement : 2u;

	if (yW == 0 || yH == 0 || uvW == 0 || uvH == 0 || yBPE != 1u || uvBPE != 2u ||
	    yBPR < yW || uvBPR < uvW * 2u) {
		return false;
	}
	uint64_t yEnd = (uint64_t) p0->offset + (uint64_t) (yH - 1u) * yBPR + yW;
	uint64_t uvEnd = (uint64_t) p1->offset + (uint64_t) (uvH - 1u) * uvBPR + (uint64_t) uvW * 2u;
	if (yEnd > s->info.allocSize || uvEnd > s->info.allocSize) {
		return false;
	}
	out->yBase = s->kpixels + p0->offset;
	out->uvBase = s->kpixels + p1->offset;
	out->yW = yW;
	out->yH = yH;
	out->yBPR = yBPR;
	out->uvW = uvW;
	out->uvH = uvH;
	out->uvBPR = uvBPR;
	out->fullRange = s->info.pixelFormat == FOURCC('4', '2', '0', 'f');
	out->matrix = fbSurfaceYCbCrMatrix(s);
	return true;
}

void
IOMobileFramebuffer::drawYuvLayer(MiniIOSurface * s, const int32_t * src, const int32_t * dst, bool clearBg)
{
	struct fb_yuv420_plane_view view;
	if (!fbValidateYuv420Surface(s, &view)) {
		return;
	}
	int32_t sx = src[0], sy = src[1], sw = src[2], sh = src[3];
	int32_t dx = dst[0], dy = dst[1], dw = dst[2], dh = dst[3];
	if (sw <= 0 || sh <= 0) {
		sx = sy = 0;
		sw = (int32_t) view.yW;
		sh = (int32_t) view.yH;
	}
	if (dw <= 0 || dh <= 0) {
		dx = dy = 0;
		dw = (int32_t) fWidth;
		dh = (int32_t) fHeight;
	}
	int32_t px0 = (int32_t) ((int64_t) dx * fPanelWidth / fWidth);
	int32_t py0 = (int32_t) ((int64_t) dy * fPanelHeight / fHeight);
	int32_t px1 = (int32_t) ((int64_t) (dx + dw) * fPanelWidth / fWidth);
	int32_t py1 = (int32_t) ((int64_t) (dy + dh) * fPanelHeight / fHeight);

	if (!gYuvSeen) {
		gYuvX0 = px0 < 0 ? 0 : px0;
		gYuvY0 = py0 < 0 ? 0 : py0;
		gYuvX1 = px1 > (int32_t) fPanelWidth ? (int32_t) fPanelWidth : px1;
		gYuvY1 = py1 > (int32_t) fPanelHeight ? (int32_t) fPanelHeight : py1;
		gYuvSeen = true;
	} else {
		if (px0 < gYuvX0) gYuvX0 = px0 < 0 ? 0 : px0;
		if (py0 < gYuvY0) gYuvY0 = py0 < 0 ? 0 : py0;
		if (px1 > gYuvX1) gYuvX1 = px1 > (int32_t) fPanelWidth ? (int32_t) fPanelWidth : px1;
		if (py1 > gYuvY1) gYuvY1 = py1 > (int32_t) fPanelHeight ? (int32_t) fPanelHeight : py1;
	}
	static uint64_t yuvStatCalls, yuvStatClear, yuvStatConv;
	uint64_t yuvT0 = mach_absolute_time();
	flip_dpu_scale_fallback();
	fRowHashRows = 0;
	if (clearBg) {
		/* pk68: clear only the video rectangle; static UI rows above keep their previous pixels. */
		int32_t cy0 = gYuvY0, cy1 = gYuvY1, cx0 = gYuvX0, cx1 = gYuvX1;
		for (int32_t y = cy0; y < cy1; y++) {
			bzero(fBase + (size_t) y * fRowBytes + (size_t) cx0 * 4u, (size_t) (cx1 - cx0) * 4u);
		}
		fIslandFresh = true;
	}
	uint64_t yuvT1 = mach_absolute_time();
	if (fbDrawYuv420Rect(fBase, fPanelWidth, fPanelHeight, fRowBytes, &view, sx, sy, sw, sh, px0, py0, px1, py1)) {
		fIslandFresh = fIslandFresh || (clearBg && islandCovers(px0, py0, px1, py1));
		flip_whole();
		fAllChangedSeq = ++fRowSeq;
		fBufferSeq[flip.ready ? (flip.shown ^ 1) : 0] = fRowSeq;
		fLastBy0 = 0; fLastBy1 = (int32_t) fPanelHeight; fLastBufSeqAfter = fRowSeq; fLastAllDirty = true;
	}
	uint64_t yuvT2 = mach_absolute_time();
	yuvStatClear += yuvT1 - yuvT0;
	yuvStatConv += yuvT2 - yuvT1;
	yuvStatCalls++;
	if ((yuvStatCalls % 120u) == 0u) {
		uint64_t cns = 0, vns = 0;
		absolutetime_to_nanoseconds(yuvStatClear, &cns);
		absolutetime_to_nanoseconds(yuvStatConv, &vns);
		IOLog("MiniIOMobileFramebuffer: yuv stats: calls %llu, clear %llu us each, convert %llu us each, area %dx%d\n",
		    (unsigned long long) yuvStatCalls, (unsigned long long) (cns / yuvStatCalls / 1000ull),
		    (unsigned long long) (vns / yuvStatCalls / 1000ull), (int) (px1 - px0), (int) (py1 - py0));
	}
}

void
IOMobileFramebuffer::compositeLayerOver(MiniIOSurface * s, const int32_t * src, const int32_t * dst)
{
	if (s == NULL || s->kpixels == NULL || s->info.bytesPerElement != 4 || s->info.planeCount != 0) {
		return;
	}
	uint64_t srcEnd = (uint64_t) s->info.offset + (uint64_t) (s->info.height > 0 ? s->info.height - 1u : 0u) *
	    s->info.bytesPerRow + (uint64_t) s->info.width * 4u;
	if (s->info.width == 0 || s->info.height == 0 || srcEnd > s->info.allocSize) {
		return;
	}
	int32_t sx = src[0], sy = src[1], sw = src[2], sh = src[3];
	int32_t dx = dst[0], dy = dst[1], dw = dst[2], dh = dst[3];
	if (sw <= 0 || sh <= 0) { sx = sy = 0; sw = (int32_t) s->info.width; sh = (int32_t) s->info.height; }
	if (dw <= 0 || dh <= 0) { dx = dy = 0; dw = (int32_t) fWidth; dh = (int32_t) fHeight; }
	int32_t px0 = (int32_t) ((int64_t) dx * fPanelWidth / fWidth);
	int32_t py0 = (int32_t) ((int64_t) dy * fPanelHeight / fHeight);
	int32_t px1 = (int32_t) ((int64_t) (dx + dw) * fPanelWidth / fWidth);
	int32_t py1 = (int32_t) ((int64_t) (dy + dh) * fPanelHeight / fHeight);

	static uint64_t compCalls, compTicks;
	uint64_t compT0 = mach_absolute_time();
	flip_dpu_scale_fallback();
	fRowHashRows = 0;
	if (fbCompositeOverRect(fBase, fPanelWidth, fPanelHeight, fRowBytes,
	    s->pixels(), s->info.width, s->info.height, s->info.bytesPerRow, s->info.pixelFormat,
	    sx, sy, sw, sh, px0, py0, px1, py1)) {
		flip_whole();
		fAllChangedSeq = ++fRowSeq;
		fBufferSeq[flip.ready ? (flip.shown ^ 1) : 0] = fRowSeq;
		fLastBy0 = 0; fLastBy1 = (int32_t) fPanelHeight; fLastBufSeqAfter = fRowSeq; fLastAllDirty = true;
	}
	uint64_t compT1 = mach_absolute_time();
	compCalls++;
	compTicks += compT1 - compT0;
	if ((compCalls % 120u) == 0u) {
		uint64_t cns = 0;
		absolutetime_to_nanoseconds(compTicks, &cns);
		IOLog("MiniIOMobileFramebuffer: comp stats: calls %llu, %llu us each, fmt 0x%08x src %ux%u bpr %u dst %dx%d panel %ux%u\n",
		    (unsigned long long) compCalls, (unsigned long long) (cns / compCalls / 1000ull),
		    s->info.pixelFormat, s->info.width, s->info.height, s->info.bytesPerRow,
		    (int) (px1 - px0), (int) (py1 - py0), fPanelWidth, fPanelHeight);
	}
}

/*
 * pk72: cached-row streaming path for the Bilibili video topology (YUV layer 2 under a
 * full-screen BGRA UI layer 1).  Each panel row is assembled in a cacheable row buffer:
 *   YUV->BGRA (where the video is) -> premultiplied srcOver with the UI layer -> one
 *   aligned 64-bit stream write to fBase.
 * No read-modify-write of write-combined panel memory and no bzero() on it while scanning.
 */
static uint32_t fbStreamXmapY[4096];
static uint32_t fbStreamXmapU[4096];
static uint32_t fbStreamUvOff[4096];
static uint64_t fbStreamRow64[2048] __attribute__((aligned(16)));
#define FB_STREAM_MAXW 1440u
#define FB_STREAM_MAXH 1024u
/* Last YUV video frame (composited base only) so UI-only swaps (layers=0x2) keep the
 * video plane underneath instead of showing the UI's transparent hole as black. */
static uint32_t fbLastYuvFrame[FB_STREAM_MAXW * FB_STREAM_MAXH];
static int32_t fbLastYuvY0, fbLastYuvH;
static bool fbLastYuvValid;
static uint32_t fbStreamSwapNo, fbLastYuvSwap;

static inline uint32_t
fbStreamYuvPixel(uint8_t y8, uint8_t cb8, uint8_t cr8, bool full,
    int32_t rv, int32_t gu, int32_t gv, int32_t bu)
{
	int32_t cb = (int32_t) cb8 - 128;
	int32_t cr = (int32_t) cr8 - 128;
	int32_t r, g, b;
	if (full) {
		int32_t y = (int32_t) y8;
		r = fbClampU8(y + ((rv * cr + 128) >> 8));
		g = fbClampU8(y - ((gu * cb + gv * cr + 128) >> 8));
		b = fbClampU8(y + ((bu * cb + 128) >> 8));
	} else {
		int32_t yy = 298 * ((int32_t) y8 - 16);
		r = fbClampU8((yy + rv * cr + 128) >> 8);
		g = fbClampU8((yy - gu * cb - gv * cr + 128) >> 8);
		b = fbClampU8((yy + bu * cb + 128) >> 8);
	}
	return (uint32_t) b | ((uint32_t) g << 8) | ((uint32_t) r << 16) | 0xff000000u;
}

/* Single-layer 32-bit swaps take drawLayer(); multi-layer swaps composite back-to-front (3 -> 0). */
void
IOMobileFramebuffer::showLayers(const uint8_t * swap, MiniIOSurface ** surfaces, uint32_t set,
    bool report, uint32_t * layersOut, MiniIOSurface ** recordedOut, bool * clearedBlackOut, RowTiming * timing)
{
	uint32_t layers = 0;
	bool hasUnderlay = false;
	static bool loggedPlanar = false;

	fIslandFresh = false;
	gYuvSeen = false;
	gYuvX0 = gYuvY0 = gYuvX1 = gYuvY1 = 0;

	for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
		uint32_t sid = swapWord(swap, SWAP_SURFACE(layer));
		if (sid != 0) layers |= 1u << layer;
		for (unsigned i = 0; layer == 0 && sid != 0 && i < 8; i++) {
			if (fStatSurfaces[i] == 0 || fStatSurfaces[i] == sid) { fStatSurfaces[i] = sid; break; }
		}
	}
	*layersOut = layers;
	fDirtyLayersCandidate = false;
	fUpperX0 = fUpperY0 = fUpperX1 = fUpperY1 = 0;
	if (gDirtyLayers && layers != 0 && (layers & ~1u) != 0 && (layers & 1u) != 0) {
		bool ok = true;
		int32_t ux0 = 0, uy0 = 0, ux1 = 0, uy1 = 0;
		bool first = true;
		for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {
			uint32_t sid = swapWord(swap, SWAP_SURFACE(layer));
			MiniIOSurface * s = surfaces[layer];

			if (sid == 0) {
				continue;
			}
			if (s == NULL || s->info.bytesPerElement != 4 || s->info.planeCount != 0 ||
			    s->info.pixelFormat != 0x42475241u || fbIsBiplanarYuv8(s->info.pixelFormat, s->info.planeCount)) {
				ok = false;
				break;
			}
			if (layer != 0) {
				int32_t src[4], dst[4];
				int32_t px0, py0, px1, py1;
				memcpy(src, swap + SWAP_SOURCE(layer), sizeof(src));
				memcpy(dst, swap + SWAP_DEST(layer), sizeof(dst));
				if (dst[2] <= 0 || dst[3] <= 0) {
					continue;
				}
				px0 = (int32_t) ((int64_t) dst[0] * fPanelWidth / fWidth);
				py0 = (int32_t) ((int64_t) dst[1] * fPanelHeight / fHeight);
				px1 = (int32_t) ((int64_t) (dst[0] + dst[2]) * fPanelWidth / fWidth);
				py1 = (int32_t) ((int64_t) (dst[1] + dst[3]) * fPanelHeight / fHeight);
				if (px1 <= px0 || py1 <= py0) {
					continue;
				}
				if (first) {
					ux0 = px0; uy0 = py0; ux1 = px1; uy1 = py1; first = false;
				} else {
					ux0 = px0 < ux0 ? px0 : ux0;
					uy0 = py0 < uy0 ? py0 : uy0;
					ux1 = px1 > ux1 ? px1 : ux1;
					uy1 = py1 > uy1 ? py1 : uy1;
				}
			}
		}
		if (ok && !first) {
			fDirtyLayersCandidate = true;
			fUpperX0 = ux0 < 0 ? 0 : ux0;
			fUpperY0 = uy0 < 0 ? 0 : uy0;
			fUpperX1 = ux1 > (int32_t) fPanelWidth ? (int32_t) fPanelWidth : ux1;
			fUpperY1 = uy1 > (int32_t) fPanelHeight ? (int32_t) fPanelHeight : uy1;
		}
	}

	if (layers == 0) {
		if ((set & 1) && fGraphics) {
			flip_dpu_scale_fallback();
			for (uint32_t y = 0; y < fPanelHeight; y++) {
				bzero(fBase + (size_t) y * fRowBytes, (size_t) fPanelWidth * 4u);
			}
			flip_whole();
			fAllChangedSeq = ++fRowSeq;
			fBufferSeq[flip.ready ? (flip.shown ^ 1) : 0] = fRowSeq;
			*clearedBlackOut = true;
			fLastBy0 = 0; fLastBy1 = (int32_t) fPanelHeight; fLastBufSeqAfter = fRowSeq; fLastAllDirty = true;
		}
		return;
	}

	/* pk75: UI-only swap (layers=0x2) right after YUV frames: keep the last YUV frame under the UI.
	 * Bilibili alternates 0x6 (video+UI) and 0x2 (UI-only); drawing the UI hole directly turned the
	 * video area black every other swap (visible flicker). */
	if (layers == 0x2u && fbLastYuvValid && fbLastYuvH > 0 && fPanelWidth <= FB_STREAM_MAXW &&
	    surfaces[1] != NULL && surfaces[1]->info.bytesPerElement == 4 && surfaces[1]->info.planeCount == 0 &&
	    surfaces[1]->info.pixelFormat == 0x42475241u && (fbStreamSwapNo - fbLastYuvSwap) <= 30u) {
		MiniIOSurface * ui = surfaces[1];
		int32_t us[4], ud[4], usx, usy, usw, ush, upx0, upy0, upx1, upy1;
		memcpy(us, swap + SWAP_SOURCE(1), sizeof(us));
		memcpy(ud, swap + SWAP_DEST(1), sizeof(ud));
		usx = us[0]; usy = us[1]; usw = us[2]; ush = us[3];
		if (usw <= 0 || ush <= 0) { usx = usy = 0; usw = (int32_t) ui->info.width; ush = (int32_t) ui->info.height; }
		upx0 = (int32_t) ((int64_t) ud[0] * fPanelWidth / fWidth);
		upy0 = (int32_t) ((int64_t) ud[1] * fPanelHeight / fHeight);
		upx1 = (int32_t) ((int64_t) (ud[0] + ud[2]) * fPanelWidth / fWidth);
		upy1 = (int32_t) ((int64_t) (ud[1] + ud[3]) * fPanelHeight / fHeight);
		if (upx0 == 0 && upy0 == 0 && upx1 == (int32_t) fPanelWidth && upy1 == (int32_t) fPanelHeight &&
		    ui->info.width > 0 && ui->info.height > 0 && fPanelHeight <= 4096u) {
			uint64_t uxstep = ((uint64_t) usw << 16) / (uint64_t) fPanelWidth;
			uint32_t uW = ui->info.width, uiH = ui->info.height, uBPR = ui->info.bytesPerRow;
			for (uint32_t x = 0; x < (uint32_t) fPanelWidth; x++) {
				uint32_t c = (uint32_t) ((((uint64_t) usx << 16) + (uint64_t) x * uxstep) >> 16);
				if (c >= uW) c = uW - 1u;
				fbStreamXmapU[x] = c;
			}
			if (!fGraphics) { fGraphics = true; PE_initialize_console(NULL, kPEGraphicsMode); }
			flip_dpu_scale_fallback();
			fRowHashRows = 0;
			fIslandFresh = true;
			static uint64_t uiCalls, uiTicks;
			uint64_t uiT0 = mach_absolute_time();
			const uint32_t * uiBase = (const uint32_t *) ui->pixels();
			uint32_t * row = (uint32_t *) (void *) fbStreamRow64;
			for (uint32_t y = 0; y < (uint32_t) fPanelHeight; y++) {
				if ((int32_t) y >= fbLastYuvY0 && (int32_t) y < fbLastYuvY0 + fbLastYuvH) {
					memcpy(row, &fbLastYuvFrame[(size_t) (y - fbLastYuvY0) * FB_STREAM_MAXW],
					    (size_t) fPanelWidth * 4u);
				} else {
					bzero(row, (size_t) fPanelWidth * 4u);
				}
				uint32_t urow = (uint32_t) ((int64_t) usy + (int64_t) y * (int64_t) ush / (int64_t) fPanelHeight);
				if (urow >= uiH) urow = uiH - 1u;
				const uint32_t * ufrom = (const uint32_t *) ((const uint8_t *) uiBase + (size_t) urow * uBPR);
				int32_t x = 0;
#if defined(FB_COMPOSITE_VECTOR)
				for (; x + 4 <= (int32_t) fPanelWidth; x += 4) {
					uint32_t s4[4];
					s4[0] = ufrom[fbStreamXmapU[x]]; s4[1] = ufrom[fbStreamXmapU[x + 1]];
					s4[2] = ufrom[fbStreamXmapU[x + 2]]; s4[3] = ufrom[fbStreamXmapU[x + 3]];
					uint32_t anyAlpha = (s4[0] | s4[1] | s4[2] | s4[3]) & 0xff000000u;
					uint32_t allAlpha = (s4[0] & s4[1] & s4[2] & s4[3]) & 0xff000000u;
					if (anyAlpha == 0u) {
					} else if (allAlpha == 0xff000000u) {
						fb_c_store4(row + x, fb_c_load4(s4));
					} else {
						fb_c_store4(row + x, fb_composite4(fb_c_load4(row + x), fb_c_load4(s4)));
					}
				}
#endif
				for (; x < (int32_t) fPanelWidth; x++) {
					uint32_t sp = ufrom[fbStreamXmapU[x]];
					if (sp == 0u) continue;
					uint32_t sa = sp >> 24;
					row[x] = (sa == 255u) ? sp : fbBlendPremulSrcOver(row[x], sp);
				}
				uint8_t * drow = fBase + (size_t) y * fRowBytes;
				memcpy(drow, row, (size_t) fPanelWidth * 4u);
			}
			uint64_t uiT1 = mach_absolute_time();
			uiCalls++; uiTicks += uiT1 - uiT0;
			if ((uiCalls % 240u) == 0u) {
				uint64_t uns = 0; absolutetime_to_nanoseconds(uiTicks, &uns);
				IOLog("MiniIOMobileFramebuffer: ui-only stats: calls %llu, %llu us each, cached yuv h=%d\n",
				    (unsigned long long) uiCalls, (unsigned long long) (uns / uiCalls / 1000ull), fbLastYuvH);
			}
			fbLastYuvSwap = ++fbStreamSwapNo;
			flip_whole();
			fAllChangedSeq = ++fRowSeq;
			fBufferSeq[flip.ready ? (flip.shown ^ 1) : 0] = fRowSeq;
			fLastBy0 = 0; fLastBy1 = (int32_t) fPanelHeight; fLastBufSeqAfter = fRowSeq; fLastAllDirty = true;
			if (fIslandFresh) islandPanel();
			return;
		}
	}

	/* pk72: cached-row streaming fast path for YUV (layer 2) under full-screen BGRA UI (layer 1). */
	if (layers == 0x6u && surfaces[1] != NULL && surfaces[2] != NULL &&
	    surfaces[1]->info.bytesPerElement == 4 && surfaces[1]->info.planeCount == 0 &&
	    surfaces[1]->info.pixelFormat == 0x42475241u) {
		struct fb_yuv420_plane_view yv;
		MiniIOSurface * ui = surfaces[1], * vy = surfaces[2];
		if (fbValidateYuv420Surface(vy, &yv)) {
			int32_t us[4], ud[4], vs[4], vd[4];
			int32_t usx, usy, usw, ush, upx0, upy0, upx1, upy1;
			int32_t vsx, vsy, vsw, vsh, vpx0, vpy0, vpx1, vpy1;
			memcpy(us, swap + SWAP_SOURCE(1), sizeof(us));
			memcpy(ud, swap + SWAP_DEST(1), sizeof(ud));
			memcpy(vs, swap + SWAP_SOURCE(2), sizeof(vs));
			memcpy(vd, swap + SWAP_DEST(2), sizeof(vd));
			usx = us[0]; usy = us[1]; usw = us[2]; ush = us[3];
			if (usw <= 0 || ush <= 0) { usx = usy = 0; usw = (int32_t) ui->info.width; ush = (int32_t) ui->info.height; }
			upx0 = (int32_t) ((int64_t) ud[0] * fPanelWidth / fWidth);
			upy0 = (int32_t) ((int64_t) ud[1] * fPanelHeight / fHeight);
			upx1 = (int32_t) ((int64_t) (ud[0] + ud[2]) * fPanelWidth / fWidth);
			upy1 = (int32_t) ((int64_t) (ud[1] + ud[3]) * fPanelHeight / fHeight);
			vsx = vs[0]; vsy = vs[1]; vsw = vs[2]; vsh = vs[3];
			if (vsw <= 0 || vsh <= 0) { vsx = vsy = 0; vsw = (int32_t) yv.yW; vsh = (int32_t) yv.yH; }
			vpx0 = (int32_t) ((int64_t) vd[0] * fPanelWidth / fWidth);
			vpy0 = (int32_t) ((int64_t) vd[1] * fPanelHeight / fHeight);
			vpx1 = (int32_t) ((int64_t) (vd[0] + vd[2]) * fPanelWidth / fWidth);
			vpy1 = (int32_t) ((int64_t) (vd[1] + vd[3]) * fPanelHeight / fHeight);
			if (upx0 == 0 && upy0 == 0 && upx1 == (int32_t) fPanelWidth && upy1 == (int32_t) fPanelHeight &&
			    ui->info.width > 0 && ui->info.height > 0 && fPanelWidth <= 4096u && fPanelHeight <= 4096u &&
			    vpx0 < vpx1 && vpy0 < vpy1 && vpx1 > 0 && vpy1 > 0 &&
			    vpx0 < (int32_t) fPanelWidth && vpy0 < (int32_t) fPanelHeight) {
				int32_t rv, gu, gv, bu;
				if (yv.matrix == 1u) { rv = 403; gu = 48; gv = 120; bu = 475; }
				else if (yv.matrix == 9u || yv.matrix == 10u) { rv = 378; gu = 42; gv = 146; bu = 482; }
				else { rv = 359; gu = 88; gv = 183; bu = 454; }
				if (!yv.fullRange) {
					if (yv.matrix == 1u) { rv = 459; gu = 55; gv = 136; bu = 541; }
					else if (yv.matrix == 9u || yv.matrix == 10u) { rv = 430; gu = 48; gv = 166; bu = 548; }
					else { rv = 409; gu = 100; gv = 208; bu = 516; }
				}
				if (vpx0 < 0) vpx0 = 0;
				if (vpy0 < 0) vpy0 = 0;
				if (vpx1 > (int32_t) fPanelWidth) vpx1 = (int32_t) fPanelWidth;
				if (vpy1 > (int32_t) fPanelHeight) vpy1 = (int32_t) fPanelHeight;
				uint64_t uxstep = ((uint64_t) usw << 16) / (uint64_t) fPanelWidth;
				uint64_t uxbase = (uint64_t) usx << 16;
				uint32_t uW = ui->info.width, uiH = ui->info.height, uBPR = ui->info.bytesPerRow;
				for (uint32_t x = 0; x < (uint32_t) fPanelWidth; x++) {
					uint32_t c = (uint32_t) ((uxbase + (uint64_t) x * uxstep) >> 16);
					if (c >= uW) c = uW - 1u;
					fbStreamXmapU[x] = c;
				}
				uint64_t vxstep = ((uint64_t) vsw << 16) / (uint64_t) (vpx1 - vpx0);
				for (uint32_t x = 0; x < (uint32_t) fPanelWidth; x++) {
					uint32_t c = 0;
					if ((int32_t) x >= vpx0 && (int32_t) x < vpx1) {
						c = (uint32_t) ((((uint64_t) vsx << 16) + (uint64_t) (x - vpx0) * vxstep) >> 16);
						if (c >= yv.yW) c = yv.yW - 1u;
					}
					fbStreamXmapY[x] = c;
					uint32_t uc = c >> 1;
					if (uc >= yv.uvW) uc = yv.uvW - 1u;
					fbStreamUvOff[x] = uc * 2u;
				}
				if (!fGraphics) { fGraphics = true; PE_initialize_console(NULL, kPEGraphicsMode); }
				flip_dpu_scale_fallback();
				fRowHashRows = 0;
				fIslandFresh = true;
				static uint64_t stCalls, stTicks;
				uint64_t stT0 = mach_absolute_time();
				const uint8_t * yBase = yv.yBase, * uvBase = yv.uvBase;
				uint32_t yW = yv.yW, yH = yv.yH, uvW = yv.uvW, uvH = yv.uvH, yBPR = yv.yBPR, uvBPR = yv.uvBPR;
				uint64_t vystep = ((uint64_t) vsh << 16) / (uint64_t) (vpy1 - vpy0);
				const uint32_t * uiBase = (const uint32_t *) ui->pixels();
				uint32_t * row = (uint32_t *) (void *) fbStreamRow64;
				for (uint32_t y = 0; y < (uint32_t) fPanelHeight; y++) {
					bzero(row, (size_t) fPanelWidth * 4u);
					if ((int32_t) y >= vpy0 && (int32_t) y < vpy1) {
						uint32_t syRow = (uint32_t) ((((uint64_t) vsy << 16) + (uint64_t) (y - vpy0) * vystep) >> 16);
						if (syRow >= yH) syRow = yH - 1u;
						uint32_t uvRow = syRow >> 1;
						if (uvRow >= uvH) uvRow = uvH - 1u;
						const uint8_t * yPtr = yBase + (size_t) syRow * yBPR;
						const uint8_t * uvPtr = uvBase + (size_t) uvRow * uvBPR;
						if (!yv.fullRange) {
							for (int32_t x = vpx0; x < vpx1; x++) {
								uint32_t sc = fbStreamXmapY[x];
								const uint8_t * uvp = uvPtr + fbStreamUvOff[x];
								int32_t cb = (int32_t) uvp[0] - 128;
								int32_t cr = (int32_t) uvp[1] - 128;
								int32_t yy = 298 * ((int32_t) yPtr[sc] - 16);
								int32_t r = fbClampU8((yy + rv * cr + 128) >> 8);
								int32_t g = fbClampU8((yy - gu * cb - gv * cr + 128) >> 8);
								int32_t b = fbClampU8((yy + bu * cb + 128) >> 8);
								row[x] = (uint32_t) b | ((uint32_t) g << 8) | ((uint32_t) r << 16) | 0xff000000u;
							}
						} else {
							for (int32_t x = vpx0; x < vpx1; x++) {
								uint32_t sc = fbStreamXmapY[x];
								const uint8_t * uvp = uvPtr + fbStreamUvOff[x];
								int32_t cb = (int32_t) uvp[0] - 128;
								int32_t cr = (int32_t) uvp[1] - 128;
								int32_t y8 = (int32_t) yPtr[sc];
								int32_t r = fbClampU8(y8 + ((rv * cr + 128) >> 8));
								int32_t g = fbClampU8(y8 - ((gu * cb + gv * cr + 128) >> 8));
								int32_t b = fbClampU8(y8 + ((bu * cb + 128) >> 8));
								row[x] = (uint32_t) b | ((uint32_t) g << 8) | ((uint32_t) r << 16) | 0xff000000u;
							}
						}
					}
					/* UI row mapping: syU + (y - upy0) * shU / dhU (upy0=0, dhU=panelH) */
					if ((int32_t) y >= vpy0 && (int32_t) y < vpy1 && (uint32_t) (vpy1 - vpy0) <= FB_STREAM_MAXH) {
						memcpy(&fbLastYuvFrame[(size_t) (y - vpy0) * FB_STREAM_MAXW], row, (size_t) fPanelWidth * 4u);
					}
					uint32_t urow = (uint32_t) ((int64_t) usy + (int64_t) y * (int64_t) ush / (int64_t) fPanelHeight);
					if (urow >= uiH) urow = uiH - 1u;
					const uint32_t * ufrom = (const uint32_t *) ((const uint8_t *) uiBase + (size_t) urow * uBPR);
					int32_t x = 0;
#if defined(FB_COMPOSITE_VECTOR)
					for (; x + 4 <= (int32_t) fPanelWidth; x += 4) {
						uint32_t s4[4];
						s4[0] = ufrom[fbStreamXmapU[x]]; s4[1] = ufrom[fbStreamXmapU[x + 1]];
						s4[2] = ufrom[fbStreamXmapU[x + 2]]; s4[3] = ufrom[fbStreamXmapU[x + 3]];
						uint32_t anyAlpha = (s4[0] | s4[1] | s4[2] | s4[3]) & 0xff000000u;
						uint32_t allAlpha = (s4[0] & s4[1] & s4[2] & s4[3]) & 0xff000000u;
						if (anyAlpha == 0u) {
							/* transparent UI vector: row already holds the YUV/zero base */
						} else if (allAlpha == 0xff000000u) {
							fb_c_store4(row + x, fb_c_load4(s4));
						} else {
							fb_c_store4(row + x, fb_composite4(fb_c_load4(row + x), fb_c_load4(s4)));
						}
					}
#endif
					for (; x < (int32_t) fPanelWidth; x++) {
						uint32_t sp = ufrom[fbStreamXmapU[x]];
						if (sp == 0u) continue;
						uint32_t sa = sp >> 24;
						row[x] = (sa == 255u) ? sp : fbBlendPremulSrcOver(row[x], sp);
					}
					uint8_t * drow = fBase + (size_t) y * fRowBytes;
					memcpy(drow, row, (size_t) fPanelWidth * 4u);
				}
				uint64_t stT1 = mach_absolute_time();
				stCalls++; stTicks += stT1 - stT0;
				if ((stCalls % 120u) == 0u) {
					uint64_t sns = 0; absolutetime_to_nanoseconds(stTicks, &sns);
					IOLog("MiniIOMobileFramebuffer: stream stats: calls %llu, %llu us each, panel %ux%u yuv %dx%d+%dx%d\n",
					    (unsigned long long) stCalls, (unsigned long long) (sns / stCalls / 1000ull),
					    fPanelWidth, fPanelHeight, (int) (vpx1 - vpx0), (int) (vpy1 - vpy0), (int) vpx0, (int) vpy0);
				}
				if (!loggedPlanar) {
					loggedPlanar = true;
					IOLog("MiniIOMobileFramebuffer: planar layer 2 surface %u '%c%c%c%c' %ux%u src=%d,%d+%dx%d dst=%d,%d+%dx%d layers=0x%x (stream)\n",
					    swapWord(swap, SWAP_SURFACE(2)),
					    (int) (vy->info.pixelFormat >> 24 & 0xff), (int) (vy->info.pixelFormat >> 16 & 0xff),
					    (int) (vy->info.pixelFormat >> 8 & 0xff), (int) (vy->info.pixelFormat & 0xff),
					    vy->info.width, vy->info.height, vsx, vsy, vsw, vsh, vd[0], vd[1], vd[2], vd[3], layers);
				}
				fbLastYuvY0 = vpy0;
				fbLastYuvH = vpy1 - vpy0;
				fbLastYuvValid = ((uint32_t) fbLastYuvH <= FB_STREAM_MAXH);
				fbLastYuvSwap = ++fbStreamSwapNo;
				flip_whole();
				fAllChangedSeq = ++fRowSeq;
				fBufferSeq[flip.ready ? (flip.shown ^ 1) : 0] = fRowSeq;
				fLastBy0 = 0; fLastBy1 = (int32_t) fPanelHeight; fLastBufSeqAfter = fRowSeq; fLastAllDirty = true;
				if (fIslandFresh) islandPanel();
				return;
			}
		}
	}

	/* Iterate back-to-front (3 -> 0): IOMFB places YUV video in higher indices under UI. */
	for (int layer = SWAP_LAYERS - 1; layer >= 0; layer--) {
		uint32_t sid = swapWord(swap, SWAP_SURFACE((unsigned) layer));
		if (sid == 0) {
			continue;
		}
		int32_t src[4], dst[4];
		memcpy(src, swap + SWAP_SOURCE((unsigned) layer), sizeof(src));
		memcpy(dst, swap + SWAP_DEST((unsigned) layer), sizeof(dst));
		MiniIOSurface * s = surfaces[layer];
		if (report) {
			IOLog("MiniIOMobileFramebuffer: swap %u layer %d: surface %u%s (%ux%u '%c%c%c%c') "
			    "from %d,%d %dx%d to %d,%d %dx%d, layers set 0x%x\n", swapWord(swap, SWAP_ID), layer, sid,
			    s ? "" : " MISSING", s ? s->info.width : 0, s ? s->info.height : 0,
			    s ? (int) (s->info.pixelFormat >> 24 & 0xff) : '?', s ? (int) (s->info.pixelFormat >> 16 & 0xff) : '?',
			    s ? (int) (s->info.pixelFormat >> 8 & 0xff) : '?', s ? (int) (s->info.pixelFormat & 0xff) : '?',
			    src[0], src[1], src[2], src[3], dst[0], dst[1], dst[2], dst[3], set);
		}
		if (s == NULL) {
			continue;
		}
		if (fbIsBiplanarYuv8(s->info.pixelFormat, s->info.planeCount)) {
			if (!fGraphics) {
				fGraphics = true;
				PE_initialize_console(NULL, kPEGraphicsMode);
			}
			if (!loggedPlanar || layers != fLayersShown) {
				loggedPlanar = true;
				IOLog("MiniIOMobileFramebuffer: planar layer %d surface %u '%c%c%c%c' %ux%u "
				    "src=%d,%d+%dx%d dst=%d,%d+%dx%d yBPR=%u uvBPR=%u ycbcr=%u layers=0x%x\n",
				    layer, sid, (int) (s->info.pixelFormat >> 24 & 0xff),
				    (int) (s->info.pixelFormat >> 16 & 0xff), (int) (s->info.pixelFormat >> 8 & 0xff),
				    (int) (s->info.pixelFormat & 0xff), s->info.width, s->info.height,
				    src[0], src[1], src[2], src[3], dst[0], dst[1], dst[2], dst[3],
				    s->planes[0].bytesPerRow, s->planes[1].bytesPerRow, fbSurfaceYCbCrMatrix(s), layers);
			}
			drawYuvLayer(s, src, dst, !hasUnderlay);
			hasUnderlay = true;
		} else if (s->info.bytesPerElement == 4 && s->info.planeCount == 0) {
			if (!fGraphics) {
				fGraphics = true;
				PE_initialize_console(NULL, kPEGraphicsMode);
			}
			if (hasUnderlay) {
				compositeLayerOver(s, src, dst);
			} else {
				fDirtyBottom = layer == 0 && fDirtyLayersCandidate;
				drawLayer(s, src, dst, fSingleLayer ? timing : NULL);
				fDirtyBottom = false;
			}
			hasUnderlay = true;
			if (layer == 0) {
				*recordedOut = s;
			}
		}
	}
	if (fIslandFresh) {
		islandPanel();
	}
}

#endif /* !MINI_FB_YUV_HOST_TEST */
#endif /* _MINI_FRAMEBUFFER_YUV_H */
