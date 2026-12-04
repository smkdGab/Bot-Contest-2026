# Sensor project research

Reviewed 2026-11-13. These are creator repositories, project logs, and manufacturer
examples. They demonstrate individual sensors or subsets of the stack; I did not
verify a project combining this exact SEN0682 + HuskyLens + LIS2DW12 + BMM350 set.
The proposed dashboard adaptations below are inferences, not features those
projects already provide for K10.

| Project / source | What its creator implemented | Practical K10 adaptation and limits |
|---|---|---|
| [XRP + HuskyLens](https://github.com/trevor-finnegan/husky_lens_xrp_functions) | Tag IDs select scripted navigation actions. A tracking example uses the largest target box for steering alignment, aggregate box area for apparent distance, and a three-frame average. | A **target alignment monitor**: chosen ID, center error, box area fraction, detection continuity, and separately labeled forward range. Box area is an apparent-size signal, not metric depth. This is a more concrete purpose than overlaying unrelated histories. |
| [Yozh: distance sensors and HuskyLens](https://hackaday.io/project/193665/logs) | A container retrieval task uses ToF sensors to find/approach objects, then tag recognition for identification and final alignment. The author reports poor tag recognition during turns and distance errors for off-center objects. | An **object acquisition monitor** showing range approach, target acquisition, centering and loss/reacquisition. A dashboard can expose the measurements; controller phase must come from a controller, not be invented. Its range sensors are different from SEN0682; per-tag metric depth requires verified sensor alignment. |
| [SEN0682 gesture and lighting project, 云天](https://mc.dfrobot.com.cn/article-319145.html) | The exact 64×8 sensor's intensity matrix becomes a grayscale image. A Mind+ image classifier recognizes hand gestures; MQTT carries results to lighting/animation applications. | An **intensity-image inspection and sample-labeling workflow** is a credible next step. It needs labeled examples and a trained model before a gesture label or score can be shown. The current dashboard supplies raw matrices and contrast controls, not a classifier. |
| [LIS2DW12 vibration dashboard](https://github.com/anhluong447/Vibration-sensor-communication-RaspberryPi) | The project describes 400 Hz acceleration acquisition, buffered storage/MQTT, and time plots, FFT spectra, spectral history and baseline comparison. | **Motion/vibration analysis**, with rolling RMS and spectral comparison, is a concrete use of the accelerometer. Our default 10 Hz telemetry is unsuitable for the project's high-frequency machinery analysis. A separate higher-rate acquisition would need validation before claiming equivalent results. |
| [DFRobot SEN0682 library](https://github.com/DFRobot/DFRobot_64x8DTOF) | Native serial examples read multipoint X/Y/Z and intensity, plus single-line and single-point data. | Native point-cloud tools are useful references, but K10 UDP exposes distance/intensity matrices, not those native X/Y coordinates. Do not copy serial commands into K10 or present a calibrated metric 3D cloud from unverified grid geometry. |
| [ArduPilot JFB200](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_HAL_ChibiOS/hwdef/JFB200/README.md) | This flight-controller design includes BMM350 and IST8310 compasses; its documentation discusses interference and an external compass option. | This is evidence of BMM350 use in a navigation stack, not a complete fusion recipe for K10. The bot does not expose the flight controller's other navigation sensors or estimator. |

## Priorities suggested by the evidence

1. **Target alignment / acquisition** has the strongest robot-task relevance:
   ID selection, center error, apparent target size and detection persistence.
   Range is a separately identified measurement until optical alignment is known.
2. **SEN0682 image inspection and labeled capture** is supported by an exact-model
   project and uses information already available in recordings. Classifier
   outputs require actual training and held-out validation.
3. **Vibration analysis** is useful for a different task, with an explicit sampling
   requirement. A sparse 10 Hz chart should not be marketed as a bearing-fault
   detector or precise motion estimator.

The existing combined map remains a tunable inspection display. Distance
clipping, intensity range, logarithmic/gamma curves and strength mix
change the view only. They do not add confidence estimates, object identity,
navigation state, or world coordinates.

## FOSS LiDAR and depth-processing libraries

These libraries are available as source, with the licenses linked below. Their
algorithms are useful references; none supplies a verified K10 sensor adapter or
creates additional measured resolution from a 512-sample packet.

| Library | Algorithms checked in primary documentation | Fit for this dashboard |
|---|---|---|
| **[PCL](https://github.com/PointCloudLibrary/pcl)** — [BSD-style license](https://github.com/PointCloudLibrary/pcl/blob/master/LICENSE.txt) | [Fast bilateral filtering](https://pointclouds.org/documentation/classpcl_1_1_fast_bilateral_filter.html) smooths organized depth; [median filtering](https://pointclouds.org/documentation/classpcl_1_1_median_filter.html) suppresses spikes. [Statistical](https://pointclouds.org/documentation/tutorials/statistical_outlier.html) and [radius](https://pointclouds.org/documentation/tutorials/remove_outliers.html) outlier removal use point neighborhoods. [Moving Least Squares](https://pointclouds.org/documentation/tutorials/resampling.html) fits local surfaces for smoothing/resampling. | Bilateral and median ideas transfer to an 8×64 depth grid. Metric-radius tests, MLS and point-cloud upsampling require justified 3D coordinates, appropriate support and parameters. Eight rows leave little vertical support; reconstructed surfaces are estimates. |
| **[Open3D](https://github.com/isl-org/Open3D)** — [MIT](https://github.com/isl-org/Open3D/blob/main/LICENSE) | [Statistical and radius outlier removal](https://www.open3d.org/docs/release/tutorial/geometry/pointcloud_outlier_removal.html), voxel downsampling, point-cloud visualization. | A good candidate for later offline 3D experiments after geometry is verified. Voxel downsampling reduces data; it does not enhance this already sparse grid. Global neighbor statistics can discard legitimate thin or distant objects. |
| **[OpenCV](https://github.com/opencv/opencv)** — [Apache-2.0](https://github.com/opencv/opencv/blob/4.x/LICENSE) | [Median and bilateral image filtering](https://docs.opencv.org/4.13.0/d4/d13/tutorial_py_filtering.html). Bilateral weighting considers both grid proximity and value difference. | The most direct conceptual fit for the current range image. A plain image filter must be adapted to exclude invalid depths; zeros must not bleed into surrounding measurements. No OpenCV runtime is needed for 512-cell browser processing. |
| **[PDAL](https://github.com/PDAL/PDAL)** — [BSD](https://github.com/PDAL/PDAL/blob/master/LICENSE.txt) | [Outlier stage](https://pdal.io/en/stable/stages/filters.outlier.html): statistical/radius methods classify outliers, which a later stage can select or remove. | Useful for repeatable offline point-cloud pipelines and larger datasets. Adds substantial machinery for this live grid; requires geometry and care distinguishing classification from actual deletion. |
| **[ROS laser_filters](https://github.com/ros-perception/laser_filters)** | Filters operate on the `sensor_msgs/LaserScan` representation for 2D planar scanners. | Useful reference for scan-filter pipelines, but SEN0682 packets are an 8-row matrix, not a planar LaserScan. A direct drop-in would misrepresent the data; introducing ROS solely for these filters is unnecessary. |
| **[libpointmatcher](https://github.com/norlab-ulaval/libpointmatcher)** | ICP registration of 2D/3D point clouds, with configurable preprocessing and matching stages. | Valuable for mapping once usable coordinates and motion constraints exist. ICP is not image denoising or super-resolution. It cannot make a trustworthy world map from the current matrices and compass alone. |

### Earlier filtering experiments

The earlier dashboard offered a bilateral filter and a median filter with 3×3
or 5×5 neighborhoods, plus masked bilinear interpolation for display. Bilateral
filtering can preserve depth steps at the cost of retaining isolated returns.
Median filtering can remove both speckle and genuine thin targets. Interpolation
changes the display grid density. The current thermal view runs at native
resolution with selectable gated median, bilateral and local surface
filters. The filters use valid neighbors with similar depth. The unfiltered
comparison shows the same scan with the selected filter bypassed.
See [methods](DASHBOARD-METHODS.md#lidar).

[TULIP (CVPR 2024)](https://openaccess.thecvf.com/content/CVPR2024/html/Yang_TULIP_Transformer_for_Upsampling_of_LiDAR_Point_Clouds_CVPR_2024_paper.html)
learns a LiDAR-specific vertical super-resolution model. Its KITTI
experiment takes 16×1024 scans and the published experiments train on the
respective datasets. Transfer to an 8×64 SEN0682 and its near-field return
loss needs paired training and validation data. The dashboard removed its
display interpolation after evaluation in the arena preview.

### Filter comparison on the synthetic arena

This comparison uses the 97 preview frames and the same ray caster with
measurement noise and random return loss bypassed for the reference. The
mean absolute error is computed only on cells with a valid raw measurement.
The last column uses reference ranges below 300 mm. The noise model is
illustrative. These figures describe the preview and support the default
choice for short range. Hardware accuracy needs a physical reference capture.

| Display filter | All valid samples (mm MAE) | Below 300 mm (mm MAE) |
|---|---:|---:|
| Off | 16.27 | 14.96 |
| Gated median | 13.01 | 7.05 |
| Bilateral | 12.14 | 8.26 |
| Local surface | 13.23 | 9.14 |

[Joint bilateral upsampling](https://www.microsoft.com/en-us/research/publication/joint-bilateral-upsampling/)
uses a registered high-resolution guide. The K10 camera and HuskyLens would
need verified alignment before supplying such a guide.

## Existing dashboards and one recommended follow-up

**[Rerun](https://github.com/rerun-io/rerun)** is the strongest fit for a separate
local analysis workspace. Its source has MIT/Apache-2.0 licensing. It supports
images, 2D annotations, scalar time series and text logs, with a shared
[timeline](https://rerun.io/docs/concepts/logging-and-ingestion/timelines) and
[configurable views](https://rerun.io/docs/reference/types/views). This is a
multimodal viewer, not a LiDAR filter library or an existing K10 integration.

**[Foxglove](https://docs.foxglove.dev/docs/visualization/panels/plot)** is another
strong robotics dashboard with plot, image and log panels. A concrete creator
example is [LeKiwi + OAK-D S2](https://foxglove.dev/blog/visualizing-depth-maps-and-pointclouds-from-the-oak-d-s2-in-foxglove):
RGB, depth and point-cloud visualization, ROS 2 integration and bandwidth work.
That camera supplies geometry the K10 matrix stream does not. This example is
not evidence for calibrated K10 point clouds, and current Foxglove product
availability should not be confused with the licensing of its individual SDKs.

**Proposal for user decision: a Rerun session inspector.** Start with a local,
read-only converter for existing schema-3 recordings and JPEG sidecars, plus a
saved compact layout. Show raw/enhanced LiDAR side by side, the independent K10
camera, HuskyLens boxes/IDs in their own sensor view, acceleration/heading,
battery, acknowledged servo commands and firmware logs on the same session
clock. Add explicit event tracks for vision-ID loss/reacquisition, impacts,
stream stale intervals, camera failures and reported watchdog rows. Scrubbing to
an event shows what every available stream reported around it. Missing data and
clock offsets remain visible; coincident events are not presented as causal
proof. This answers concrete questions such as “did detection disappear during
a commanded servo movement?” or “did the camera fail near a watchdog event?”
without pretending these sensors form a calibrated fused scene.

The initial deliverable would be recording conversion, a reusable layout and
round-trip timestamp/sidecar tests. A subsequent live bridge can consume the
existing session's bounded event handoff without opening a second bot connection.
No automatic control, actuator publishing, ROS stack, cloud upload or fabricated
3D geometry is part of this proposal. It introduces an optional Rerun dependency
for analysis; the existing terminal-style browser remains available. This
proposal is documented for approval and is **not implemented** by this change.

**Recommendation: defer the additional viewer.** The current dashboard already
reconstructs synchronized values during replay. Rerun would improve incident
navigation and flexible layouts, but adding another viewer and dependency is
hard to justify until a specific investigation exceeds the existing replay.
Prioritize useful improvements to the single dashboard and retain this proposal
as a reference rather than an approved implementation.
## LiDAR visual analysis

The K10 provides two 64×8 grids per scan, distance in millimeters and raw return
strength. The comparison below prioritizes methods that preserve those
measurements, work with incomplete scans and work during live viewing and replay.

### Scientific literature

| Source | Finding | Application to the SEN0682 dashboard |
|---|---|---|
| [Cleveland and McGill, JASA 1984](https://faculty.washington.edu/aragon/classes/hcde511/s12/readings/cleveland84.pdf) and [Heer and Bostock, CHI 2010](https://idl.uw.edu/papers/crowdsourcing-graphical-perception) | Position on a shared axis supports quantitative comparison. Color can reveal patterns across a matrix. | Use position and meter ticks in the range profile. Use color for locating features in the grids and integers for examining individual cells. |
| [Milioto et al., RangeNet++, IROS 2019](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/milioto2019iros.pdf) and [Fan et al., RangeDet, ICCV 2021](https://openaccess.thecvf.com/content/ICCV2021/papers/Fan_RangeDet_In_Defense_of_Range_View_for_LiDAR-Based_3D_Object_ICCV_2021_paper.pdf) | A range image preserves the sampling organization while allowing each pixel to carry range and intensity. The papers project rotating LiDAR points into organized images for inference. | Use the sensor's native organization directly. Preserve row and column indices across the profile, both heatmaps and the numeric table. |
| [Kong et al., Rethinking Range View, ICCV 2023](https://openaccess.thecvf.com/content/ICCV2023/papers/Kong_Rethinking_Range_View_Representation_for_LiDAR_Segmentation_ICCV_2023_paper.pdf) | Range-view representations are compact. The mapping from 3D to 2D affects which geometric relationships are preserved. | Label the horizontal axis as sensor columns and the vertical axis as measured range. Reserve metric geometry for a source with known ray directions. |
| [Hovmöller, Tellus 1949](https://doi.org/10.1111/j.2153-3490.1949.tb01260.x) and [Chen et al., RA-L/IROS 2021](https://www.ipb.uni-bonn.de/pdfs/chen2021ral-iros.pdf) | A space–time diagram shows persistent and transient features. The LiDAR paper uses pose-compensated residual range images and a trained segmentation model. | Stack per-column minima in time to inspect persistence and packet gaps. A change in the plot is a range change and can result from movement of the sensor, movement of a target or sensor noise. |
| [Crameri et al., Nature Communications 2020](https://www.nature.com/articles/s41467-020-19160-7) and [Nuñez et al., PLOS ONE 2018](https://doi.org/10.1371/journal.pone.0199239) | Sequential lightness improves ordering and helps readers distinguish adjacent values. | Use a fixed dark-to-light scale in the history. Raw heatmaps offer the familiar SensorsScreen colors with numeric scale limits and a black mask for invalid distance. |
| [Kashani et al., Sensors 2015](https://www.mdpi.com/1424-8220/15/11/28099) | Return intensity depends on range, incidence angle, target properties and instrument response. | Display the exact intensity and permit contrast adjustment for reading the image. Use matching frame IDs and timestamps for side-by-side comparisons. |

### Open-source implementations

| Project | Visualization it provides | Decision for this dashboard |
|---|---|---|
| [Ouster SDK range and reflectivity example](https://github.com/ouster-lidar/ouster-sdk/blob/master/examples/representations_example.cpp) | Organized field images, coordinate lookup and explicit treatment of sensor-specific scan layout. | Display synchronized distance and strength side by side on demand. Keep a latest-sample mode for independently functioning channels. |
| [Kitware LidarView](https://github.com/Kitware/LidarView) | Live and recorded scans, per-attribute color, point spreadsheet and multiple-frame displays. | Provide a switchable 512-cell numeric table, frame labels and a bounded history view. A spreadsheet preserves the exact values behind a color. |
| [PCL RangeImageVisualizer](https://pointclouds.org/documentation/tutorials/range_image_visualization.html) | An image and a point-cloud view of one range image, with a shared set of samples. | Use a linked cell cursor across the numeric table, both images and the range profile. |
| [Foxglove Studio](https://github.com/foxglove/studio) and [Foxglove 3D panel](https://docs.foxglove.dev/docs/visualization/panels/3d) | Plots and spatial views keyed to the recording clock. The 3D view expects transforms and spatially typed readings. | Let a click on the recent range history seek to the recorded scan time. |
| [PRBonn LiDAR-MOS](https://github.com/PRBonn/LiDAR-MOS) | Displays or derives information from sequences of range images, using calibrated geometry and estimated motion for segmentation. | Retain the temporal view as a diagnostic of the sensor streams. The source data needed for the segmentation workflow are absent in the K10 recording. |
| [DFRobot SEN0682 library](https://github.com/DFRobot/DFRobot_64x8DTOF) | Multipoint data over the sensor's native serial interface, including XYZ for compatible configurations. | Metric 3D becomes possible if recorded per-ray geometry or native XYZ is made available through a verified interface. The current K10 UDP streams supply the two raw matrices. |

The selected changes are the linked raw inspector, exact frame matching and
the column–time distance map. The inspector runs in the existing browser and
the history derives from the same validated samples used for recording.

### Combining two channels

| Approach and evidence | Use and limits on the K10 |
|---|---|
| [INFOMAR LiDAR analysis by Coveney](https://eprints.gla.ac.uk/87718/1/87718.pdf), figures 2, 4 and 6, plots depth against the return attribute to inspect their relationship. [Becker and Cleveland](https://doi.org/10.1080/00401706.1987.10488204) show linked scatterplot interaction. | Compare measured range against measured raw strength with separate axes and a cursor linked to both grids. The optional log axis opens up low signal values. [Kashani et al.](https://www.mdpi.com/1424-8220/15/11/28099) describe dependence on range, angle, target properties and instrument response. The graph supports inspection of weak close returns and clusters without fitting a calibration or assigning a material. |
| [Teuling et al.](https://doi.org/10.1002/joc.2153) explain two-variable color maps and the need to relate both variables to a two-dimensional legend. The [ArcGIS relationship renderer](https://developers.arcgis.com/javascript/latest/references/core/smartMapping/renderers/relationship/) gives an implementation of a classified two-axis legend. | The combined map assigns one color to each combination of three distance bands and three strength bands. Labeled cuts and per-class counts make the encoding auditable. An exact readout resolves boundary cases and within-band differences. |
| [PCL border tutorial](https://pointclouds.org/documentation/tutorials/range_image_border_extraction.html) and [open-source extractor](https://github.com/PointCloudLibrary/pcl/blob/master/features/include/pcl/features/range_image_border_extractor.h) describe visualizing range-image discontinuities. [Kim et al.](https://doi.org/10.1109/TIP.2016.2601262) document cases where depth and intensity boundaries differ. | Overlay horizontal and vertical neighbor differences and show separate categories for depth steps, signal steps and coincident steps. This dashboard uses local grid differences. PCL's geometric obstacle, occlusion and veil categories depend on geometry and are outside that classification. |
| [Kopf et al., Joint Bilateral Upsampling](https://www.microsoft.com/en-us/research/publication/joint-bilateral-upsampling/) combine a low-resolution solution with a registered high-resolution guide. [Kim et al.](https://pubmed.ncbi.nlm.nih.gov/27552747/) demonstrate texture copying and depth bleeding under simpler guided schemes. | Use both native 8×64 channels to examine edges. Both have the same resolution and the current K10 integration supplies no registered high-resolution guide. A future denoising change needs a stationary capture protocol, measured intra-surface noise and a thin-object retention check. The current profile uses the documented local support rule and preserves isolated returns in the raw views. |
| [Matplotlib's colormap guide](https://matplotlib.org/stable/users/explain/colors/colormaps.html) describes ordered color and lightness for sequential data. [Tomasi and Manduchi](https://users.cs.duke.edu/~tomasi/papers/tomasi/tomasiIccv98.pdf) restrict spatial filtering by differences in the measured values. | Thermal colors follow distance and strength gives modest shading. Depth gates both display filters, so a bright or weak surface cannot replace the range boundary. The current cutoffs are starting values for the display. Quantifying denoising on the physical sensor requires a stationary recording and a pass with a thin target. |
