# Aerial images for the sandbox

The sandbox drapes an aerial photo on the ground and under the 2D map when the file named by the scene is here.
Images are **not** part of the repository (`*.png` and `*.jpg` in this folder are git-ignored): use imagery you are
licensed to use, for example the City of Milan's open orthophotos, or your own drone survey.

| Environment | File | Size | Calibration |
|---|---|---|---|
| `citylife` | `citylife.png` | 833 x 1032 px, north up | home pad at pixel (330, 500), 1.1 m per pixel |

The CityLife scene geometry was laid out from an 833 x 1032 px north-up view of Parco Tre Torri covering Viale
Berengario (left) to Viale Cassiodoro (right) and Viale Duilio (top) to Viale Ezio (bottom). An image with the same
framing lines up with the buildings and the no-fly zones; a different one needs its calibration in
`src/Kite.Simulation/CityLifeScene.cs` (`CityLifeScene.Image`).
