# Sample map: a site near the lunar south pole

Open `shackleton_ridge_site.qgs` in QGIS. It shows the ridge between Shackleton and
de Gerlache craters.

| File | What |
|------|------|
| `dem/site01_near_5m.tif` | Elevation, 1.2 km square around the lander, 5 m per pixel |
| `dem/site01_far_100m.tif` | Elevation, 16 km square, 100 m per pixel |
| `contours_1m.geojson` | 1 m contours of the near tile |
| `site_layout.geojson` | Drivable area, lander, vehicle, science packages with keep-out zones, boulders, drill site |
| `site_frame.json` | How the simulator's coordinates relate to the map's |

**The ground is real; everything on it is made up.** The lander, boulders, science packages
and drill site are invented for a simulation.

QGIS may say "No transform is available" between the Moon and WGS 84. The map is still
correct. Starting QGIS with `PROJ_IGNORE_CELESTIAL_BODY=YES` avoids the message; then
don't add layers of the Earth to the project.

CRS: `IAU_2015:30135`, south polar stereographic on a sphere of 1737.4 km.

## Source

The elevation is cut and resampled from NASA GSFC PGDA, "South Pole Landing Site LOLA
DEMs", Site01: https://pgda.gsfc.nasa.gov/data/LOLA_5mpp/ . Please cite Barker et al.
(2021), Planetary & Space Science 203, 105119, doi:10.1016/j.pss.2020.105119. sci_Zone
claims no rights in NASA's data, and NASA does not endorse this software.
