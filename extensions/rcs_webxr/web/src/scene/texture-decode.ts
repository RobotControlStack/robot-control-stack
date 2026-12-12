// Decodes texture assets (PNG or JPEG bytes) into ImageBitmaps for the scene builder.

import type { TextureAsset } from "../protocol/codec";
import type { DecodedImage } from "./builder";

/** The browser function used to decode; injected in tests. */
export type CreateImageBitmap = (image: Blob, options?: ImageBitmapOptions) => Promise<ImageBitmap>;

const MIME: Readonly<Record<TextureAsset["format"], string>> = { png: "image/png", jpeg: "image/jpeg" };

/**
 * Decoding options. `imageOrientation: "flipY"` stores the last image row first, so texture coordinate
 * v = 0 is the bottom of the image, the exporter's (OpenGL) UV convention; three.js ignores `flipY` for
 * ImageBitmaps. No premultiplied alpha (three.js blends straight alpha) and no colour-space conversion
 * (the pixels are taken as sRGB, as MuJoCo does).
 */
export const DECODE_OPTIONS: ImageBitmapOptions = {
  imageOrientation: "flipY",
  premultiplyAlpha: "none",
  colorSpaceConversion: "none",
};

/** Decodes one texture asset. The bitmap is owned by the caller (the built scene closes it on dispose). */
export async function decodeTexture(
  asset: TextureAsset,
  create: CreateImageBitmap = (image, options) => createImageBitmap(image, options),
): Promise<DecodedImage> {
  const blob = new Blob([asset.data as Uint8Array<ArrayBuffer>], { type: MIME[asset.format] });
  const bitmap = await create(blob, DECODE_OPTIONS);
  return {
    source: bitmap,
    width: bitmap.width,
    height: bitmap.height,
    hasAlpha: asset.format === "png",
    close: () => {
      bitmap.close();
    },
  };
}
