---
name: view-image
description: Look at an image file in your own scratch directory ($SCRATCH of exec-script), such as a screenshot or plot a script saved there. The image is attached to your visual input so you can see it. Files anywhere else are refused.
args:
  path: required string — the file's path, absolute or relative to your scratch directory
---

# view-image

Returns a PNG, JPEG or WEBP file of at most 10 MB to your visual input, the
way `camera-capture` returns a photo. Images larger than 1568 px on a side are
scaled down. Only the most recent image is kept in view.

Only a file whose real location is inside your own scratch directory is
returned. A path elsewhere, or a link that leads elsewhere, is refused.

## Example

```json
{"thought": "look at the screenshot the script saved", "tool": "view-image", "path": "after.png"}
```
