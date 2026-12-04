import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";

const source = await readFile(new URL("../web/dashboard.js", import.meta.url), "utf8");
const { attachCameraImage } = await import("data:text/javascript," + encodeURIComponent(source));
const jpeg = "/api/camera/oak.jpg";
const stream = "/api/camera/oak.mjpg";

class PreviewImage extends EventTarget {
  removeAttribute(name) {
    delete this[name];
  }
}

test("camera prefers MJPEG, falls back to JPEG and returns to MJPEG", ({ mock }) => {
  mock.timers.enable({ apis: ["setTimeout", "Date"], now: 1000 });
  const image = new PreviewImage();
  const setActive = attachCameraImage(image, jpeg, stream);
  setActive(true);
  assert.equal(image.src, stream + "?t=1000");

  image.dispatchEvent(new Event("error"));
  assert.equal(image.src, jpeg + "?t=1000");
  image.dispatchEvent(new Event("load"));
  assert.equal(image.hidden, false);
  mock.timers.tick(5000);
  assert.equal(image.src, stream + "?t=6000");
  mock.timers.tick(5000);
  assert.equal(image.src, stream + "?t=6000");

  setActive(false);
  assert.equal(image.src, undefined);
  assert.equal(image.hidden, true);
  setActive(true);
  assert.equal(image.src, stream + "?t=11000");
});

test("a JPEG-only preview stops polling when hidden", ({ mock }) => {
  mock.timers.enable({ apis: ["setTimeout", "Date"], now: 1000 });
  const image = new PreviewImage();
  const setActive = attachCameraImage(image, jpeg);
  setActive(true);
  assert.equal(image.src, jpeg + "?t=1000");
  setActive(false);
  mock.timers.tick(5000);
  assert.equal(image.src, undefined);
});
