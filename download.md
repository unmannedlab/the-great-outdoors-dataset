---
layout: default
title: Download
permalink: /download/
---

<section class="page-hero">
  <div class="wrap page-hero__grid">
    <div>
      <p class="eyebrow">Dataset access</p>
      <h1>Download synchronized sensor data and annotations.</h1>
      <p>Use the links below to access current annotation packages, raw ROS bags, trajectory previews, and the ontology definition.</p>
    </div>
  </div>
</section>

{% include go-mini.html %}

<section class="section section--notice">
  <div class="wrap">
    <div class="notice">
      <strong>Dataset notes &amp; known issues:</strong>
      (1) The 2024 dataset contains partial LiDAR data loss.
      (2) January 2025 camera and Ouster transforms vary by recording. Match the exact bag filename, including <code>_newcal</code> when present, in <a href="{{ '/calibration/calib_2025.yaml' | relative_url }}">calib_2025.yaml</a>. The original v0.2.0 devkit used a single January camera calibration. Check <a href="{{ '/platform/' | relative_url }}#calibration">profile selection</a> before reusing camera projections.
      (3) Navtech radar header timestamps in raw ROS bags drifted on <code>2025-01-23-*</code>, <code>tamu_full_high_speed_run_1</code>, <code>morning_run_2</code>, and slightly on <code>route1_morning</code> (and Jan 23 morning bags <code>11-44-47</code>, <code>12-37-23</code>, <code>12-43-56</code> have partial radar packet loss). For these runs use the corrected Oxford archives. The sync CSVs map original PNG filenames to corrected sweep times. They do not give individual FFT packet times. The raw FFT offset applies only to synchronized headers. Bag receive time includes transport delay.
    </div>
  </div>
</section>

<section class="section">
  <div class="wrap">
    <div class="section-head">
      <div>
        <p class="eyebrow">Bulk access</p>
        <h2>Download manifest.</h2>
      </div>
      <p>Use the JSON manifest to script downloads across raw ROS bags, radar packages, and annotations.</p>
    </div>
    <div class="download-grid download-grid--compact">
      <article class="card download-card">
        <span class="tag">Manifest</span>
        <h3>All Download Links</h3>
        <p>Get file links and sizes for all 17 ROS bags and 16 radar archives, plus calibration and annotation links. The manifest includes SHA-256 checksums for all radar archives and v2 annotation ZIPs.</p>
        <a class="button" href="{{ '/google_link.json' | relative_url }}" download>Download JSON</a>
      </article>
      <article class="card download-card">
        <span class="tag">Hugging Face</span>
        <h3>Hugging Face Bucket</h3>
        <p>All 17 ROS bags and 16 radar archives are available here. The bags alone total 1.13 TB. To download one route, use the links below. For a full sync, run <code>hf buckets sync hf://buckets/maskjp/the-great-outdoors-dataset ./go_dataset</code></p>
        <a class="button" href="https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset">Open Bucket</a>
      </article>
      <article class="card download-card">
        <span class="tag">Python SDK &amp; CLI (Apache-2.0)</span>
        <h3>Great Outdoors Devkit</h3>
        <p>For January calibration schema 2, use <code>go-devkit</code> v0.3.0 or later. From a compatible checkout, run <code>python -m pip install .</code>. For a local wheel, run <code>python -m pip install ./great_outdoors_devkit-{{ site.devkit.version }}-py3-none-any.whl</code>.</p>
        <p>Refresh an existing dataset with <code>go-devkit download --task calibrations --out /path/to/data</code>. The devkit upgrades the original v0.2.0 winter YAML and warns if a locally modified file needs attention.</p>
        <div class="button-row">
          <a class="button" href="https://github.com/{{ site.devkit.repository }}/releases/download/v{{ site.devkit.version }}/great_outdoors_devkit-{{ site.devkit.version }}-py3-none-any.whl">Download wheel</a>
          <a class="button button--quiet" href="https://github.com/{{ site.devkit.repository }}/releases/tag/v{{ site.devkit.version }}">Release notes</a>
        </div>
        <p><a href="https://github.com/{{ site.devkit.repository }}">Source code and installation guide</a></p>
      </article>
    </div>
  </div>
</section>

<section class="section section--paper" id="v2-annotations">
  <div class="wrap">
    <div class="section-head">
      <div>
        <p class="eyebrow">Curated downloads</p>
        <h2>Modality-specific packages.</h2>
      </div>
      <p>Download only the released annotation package you need, then use the raw ROS bag table for full sensor replay.</p>
    </div>
    <div class="download-grid download-grid--compact">
      <article class="card download-card">
        <span class="tag">Ontology</span>
        <h3>Ontology Definition</h3>
        <p>Semantic class ontology for interpreting labels and semantic categories.</p>
        <a class="button" href="{{ '/images/go_semantic.svg' | relative_url }}">Open Ontology</a>
      </article>
      <article class="card download-card">
        <span class="tag">RGB labels (v2)</span>
        <h3>RGB Segmentation</h3>
        <p>RGB semantic segmentation package (2,784 frames, route-aware sequence-disjoint splits; legacy v1 preserved under <code>annotations/</code>).</p>
        <a class="button" href="https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset/resolve/annotations_v2/go_rgb_segmentation.zip">Download</a>
      </article>
      <article class="card download-card">
        <span class="tag">Captions (v2)</span>
        <h3>RGB Captions</h3>
        <p>Human-refined short and long caption annotations for RGB frames (1,765 triplets, route-aware sequence-disjoint splits).</p>
        <a class="button" href="https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset/resolve/annotations_v2/go_rgb_caption.zip">Download</a>
      </article>
      <article class="card download-card">
        <span class="tag">Thermal labels (v2)</span>
        <h3>LWIR Segmentation</h3>
        <p>Long-wave infrared semantic segmentation package (2,617 uniform 1-channel thermal frames, route-aware sequence-disjoint splits).</p>
        <a class="button" href="https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset/resolve/annotations_v2/go_lwir_segmentation.zip">Download</a>
      </article>
      <article class="card download-card">
        <span class="tag">Thermal labels (Refined v2)</span>
        <h3>LWIR Segmentation Refined</h3>
        <p>775 manually refined LWIR semantic masks pairing 1-to-1 with images in <code>go_lwir_segmentation.zip</code>.</p>
        <a class="button" href="https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset/resolve/annotations_v2/go_lwir_segmentation_refined.zip">Download</a>
      </article>
      <article class="card download-card">
        <span class="tag">Calibration</span>
        <h3>2024 Sensor Calibration</h3>
        <p>Recovered LiDAR&harr;Radar, LiDAR&harr;RTK GPS (<code>/lester/fix</code>), time offsets, and <code>/tf_static</code> for April 2024 bags.</p>
        <a class="button" href="{{ '/calibration/calib_2024.yaml' | relative_url }}" download>Download YAML</a>
      </article>
      <article class="card download-card">
        <span class="tag">Calibration</span>
        <h3>2025 Sensor Calibration</h3>
        <p>January camera and Ouster transforms by bag, with shared LiDAR-relative radar and RTK GPS (<code>/lester/fix</code>) calibrations and time offsets. This schema (version 2) requires <code>go-devkit</code> v0.3.0 or another loader that supports <code>tf_profiles</code>. Devkit v0.2.0 cannot read it. See <a href="{{ '/platform/' | relative_url }}#calibration">profile selection</a>.</p>
        <a class="button" href="{{ '/calibration/calib_2025.yaml' | relative_url }}" download>Download YAML</a>
      </article>
      <article class="card download-card">
        <span class="tag">Radar sync</span>
        <h3>Radar Timestamp Sync</h3>
        <p>Anchor-interpolated <code>header.stamp &rarr; bag_time</code> CSV mappings (with nominal 70 ms sweep offset) for drifted Oxford polar radar archives (Jan 23 &amp; 2024 runs) plus summary.</p>
        <a class="button" href="{{ '/calibration/radar_timestamp_sync.zip' | relative_url }}" download>Download ZIP</a>
      </article>
    </div>
  </div>
</section>

<section class="section">
  <div class="wrap">
    <div class="section-head">
      <div>
        <p class="eyebrow">Raw sequences</p>
        <h2>ROS bag downloads with trajectory previews.</h2>
      </div>
      <p>Each bag contains the original synchronized sensor topics. Use the trajectory maps to select the route before downloading the raw data.</p>
    </div>

    <div class="trajectory-overview">
      <figure class="image-frame trajectory-overview__map">
        <a href="{{ '/images/gps_trajectory_maps/combined/all_bags_trajectory.html' | relative_url }}">
          <img src="{{ '/images/gps_trajectory_maps/combined/all_bags_trajectory.png' | relative_url }}" alt="Combined GPS trajectories for all raw ROS bags">
        </a>
        <figcaption class="caption">Combined trajectory map for all recorded bags.</figcaption>
      </figure>
      <div class="trajectory-overview__stats">
        <div class="card metric">
          <strong>{{ site.data.trajectories | size }}</strong>
          <span>trajectory maps</span>
        </div>
        <div class="card metric">
          <strong>34.18 km</strong>
          <span>total recorded route length (4.8 hr across 17 bags)</span>
        </div>
        <div class="card metric">
          <strong>0</strong>
          <span>flagged GPS trajectory problems</span>
        </div>
        <a class="button" href="{{ '/images/gps_trajectory_maps/combined/all_bags_trajectory.html' | relative_url }}">Open Interactive Map</a>
      </div>
    </div>

    <div class="trajectory-year">
      <div class="trajectory-year__head">
        <h3>2025 ROS Bags</h3>
        <p>January 2025 collection sequences.</p>
      </div>
      <div class="trajectory-grid">
        {% for trajectory in site.data.trajectories %}
        {% if trajectory.name contains '2025-' %}
      <article class="card trajectory-card">
        <a class="trajectory-card__map" href="{{ trajectory.map_html | relative_url }}" aria-label="Open interactive trajectory map for {{ trajectory.name }}">
          <img src="{{ trajectory.map_png | relative_url }}" alt="GPS trajectory map for {{ trajectory.name }}" loading="lazy">
        </a>
        <div class="trajectory-card__body">
          <span class="tag">ROS bag</span>
          <h3>{{ trajectory.name }}</h3>
          <dl class="trajectory-meta">
            <div>
              <dt>Length</dt>
              <dd>{{ trajectory.length_km }} km</dd>
            </div>
            <div>
              <dt>Duration</dt>
              <dd>{{ trajectory.duration_min }} min</dd>
            </div>
            <div>
              <dt>GPS points</dt>
              <dd>{{ trajectory.point_count }}</dd>
            </div>
          </dl>
          <div class="button-row">
            {% if trajectory.download_url %}
            <a class="button" href="{{ trajectory.download_url }}">Download Bag{% if trajectory.bag_size_bytes %} ({{ trajectory.bag_size_bytes | divided_by: 1000000000.0 | round: 2 }} GB){% endif %}</a>
            {% else %}
            <span class="button button--disabled" aria-disabled="true">No Bag Link</span>
            {% endif %}
            {% if trajectory.radar_download_url %}
            <a class="button button--quiet" href="{{ trajectory.radar_download_url }}">Download Radar{% if trajectory.radar_size_bytes %} ({{ trajectory.radar_size_bytes | divided_by: 1000000000.0 | round: 2 }} GB){% endif %}</a>
            {% endif %}
            <a class="button button--quiet" href="{{ trajectory.map_html | relative_url }}">Open Map</a>
          </div>
        </div>
      </article>
        {% endif %}
        {% endfor %}
      </div>
    </div>

    <div class="trajectory-year">
      <div class="trajectory-year__head">
        <h3>2024 ROS Bags</h3>
        <p>April 2024 collection sequences. Known issue: The 2024 dataset contains partial LiDAR data loss.</p>
      </div>
      <div class="trajectory-grid">
        {% for trajectory in site.data.trajectories %}
        {% if trajectory.name contains '2024-' %}
      <article class="card trajectory-card">
        <a class="trajectory-card__map" href="{{ trajectory.map_html | relative_url }}" aria-label="Open interactive trajectory map for {{ trajectory.name }}">
          <img src="{{ trajectory.map_png | relative_url }}" alt="GPS trajectory map for {{ trajectory.name }}" loading="lazy">
        </a>
        <div class="trajectory-card__body">
          <span class="tag">ROS bag</span>
          <h3>{{ trajectory.name }}</h3>
          <dl class="trajectory-meta">
            <div>
              <dt>Length</dt>
              <dd>{{ trajectory.length_km }} km</dd>
            </div>
            <div>
              <dt>Duration</dt>
              <dd>{{ trajectory.duration_min }} min</dd>
            </div>
            <div>
              <dt>GPS points</dt>
              <dd>{{ trajectory.point_count }}</dd>
            </div>
          </dl>
          <div class="button-row">
            {% if trajectory.download_url %}
            <a class="button" href="{{ trajectory.download_url }}">Download Bag{% if trajectory.bag_size_bytes %} ({{ trajectory.bag_size_bytes | divided_by: 1000000000.0 | round: 2 }} GB){% endif %}</a>
            {% else %}
            <span class="button button--disabled" aria-disabled="true">No Bag Link</span>
            {% endif %}
            {% if trajectory.radar_download_url %}
            <a class="button button--quiet" href="{{ trajectory.radar_download_url }}">Download Radar{% if trajectory.radar_size_bytes %} ({{ trajectory.radar_size_bytes | divided_by: 1000000000.0 | round: 2 }} GB){% endif %}</a>
            {% endif %}
            <a class="button button--quiet" href="{{ trajectory.map_html | relative_url }}">Open Map</a>
          </div>
        </div>
      </article>
        {% endif %}
        {% endfor %}
      </div>
    </div>
  </div>
</section>

<section class="section">
  <div class="wrap">
    <div class="section-head">
      <div>
        <p class="eyebrow">ROS topics</p>
        <h2>Raw bag contents.</h2>
      </div>
      <p>Verified topic inventory across all 17 released ROS 1 bags (6 April 2024 + 11 January 2025). Some secondary topics differ between the 2024 and 2025 campaigns as noted below.</p>
    </div>
    <div class="table-wrap">
      <table>
        <thead>
          <tr>
            <th>Topic name</th>
            <th>Message type</th>
            <th>Coverage &amp; rate</th>
            <th>Description</th>
          </tr>
        </thead>
        <tbody>
          <tr><td><code>/Navtech/FFTData</code></td><td>nav_ross/HighPrecisionFFTData</td><td>17/17 (~1600 msg/s; 4 Hz)</td><td>Navtech CTS350-X radar FFT azimuth data (400 azimuths/rev, 6000 bins @ 0.0438 m/bin, CW)</td></tr>
          <tr><td><code>/Navtech/Configuration_Topic</code></td><td>nav_ross/nav_msg</td><td>17/17</td><td>Navtech radar configuration metadata (range resolution, encoder size 5600, rotation rate)</td></tr>
          <tr><td><code>/lester/lidar_points</code></td><td>sensor_msgs/PointCloud2</td><td>17/17 (~10 Hz)</td><td>Ouster OS1-64 LiDAR point clouds (frame: <code>lester/ouster_center_link</code>)</td></tr>
          <tr><td><code>/lester/ouster_center/imu</code></td><td>sensor_msgs/Imu</td><td>17/17 (~100 Hz)</td><td>Raw IMU measurements from the Ouster OS1-64 LiDAR IMU</td></tr>
          <tr><td><code>/lester/ouster_center/reflec_image</code></td><td>sensor_msgs/Image</td><td>11/17 (2025 only, ~10 Hz)</td><td>Reflectivity image generated by the Ouster LiDAR</td></tr>
          <tr><td><code>/lester/lwir_front/camera_info</code></td><td>sensor_msgs/CameraInfo</td><td>17/17 (~59 Hz)</td><td>Intrinsics of the FLIR Boson 640 thermal camera</td></tr>
          <tr><td><code>/lester/lwir_front/image_rect/compressed</code></td><td>sensor_msgs/CompressedImage</td><td>17/17 (~59 Hz)</td><td>Compressed rectified LWIR thermal image stream</td></tr>
          <tr><td><code>/lester/stereo_left/camera_info</code></td><td>sensor_msgs/CameraInfo</td><td>17/17 (~30 Hz)</td><td>Left RGB camera intrinsics</td></tr>
          <tr><td><code>/lester/stereo_left/image_rect_color/compressed</code></td><td>sensor_msgs/CompressedImage</td><td>17/17 (~30 Hz)</td><td>Use the recorded P for the left rectified image. The 09:44 January 24 rewrite has five zero header stamps. Receive-time fallback can reorder adjacent frames.</td></tr>
          <tr><td><code>/lester/stereo_right/camera_info</code></td><td>sensor_msgs/CameraInfo</td><td>17/17 (~30 Hz)</td><td>Right RGB camera intrinsics</td></tr>
          <tr><td><code>/lester/stereo_right/image_rect_color/compressed</code></td><td>sensor_msgs/CompressedImage</td><td>17/17 (~30 Hz)</td><td>Compressed rectified image stream from the right RGB camera</td></tr>
          <tr><td><code>/lester/rear_center/camera_info</code></td><td>sensor_msgs/CameraInfo</td><td>17/17 (~30 Hz)</td><td>Rear center RGB camera intrinsics</td></tr>
          <tr><td><code>/lester/rear_center/image_rect_color/compressed</code></td><td>sensor_msgs/CompressedImage</td><td>17/17 (~30 Hz)</td><td>Compressed rectified image stream from the rear center RGB camera</td></tr>
          <tr><td><code>/lester/fix</code></td><td>sensor_msgs/NavSatFix</td><td>17/17 (~4 Hz)</td><td>SparkFun RTK Facet GPS fix (present in all bags; primary RTK GPS topic)</td></tr>
          <tr><td><code>/lester/time_reference</code></td><td>sensor_msgs/TimeReference</td><td>17/17 (~4 Hz)</td><td>GPS time reference synchronized with <code>/lester/fix</code></td></tr>
          <tr><td><code>/lester/ublox/fix</code></td><td>sensor_msgs/NavSatFix</td><td>16/17 (~1 Hz)</td><td>Standard u-blox GPS fix (absent in 1 Jan 23 bag; mirrored on <code>/lester/gps</code>; use <code>/lester/fix</code> for RTK)</td></tr>
          <tr><td><code>/lester/vel</code></td><td>geometry_msgs/TwistStamped</td><td>6/17 (2024 only, ~4 Hz)</td><td>GPS-derived linear velocity</td></tr>
          <tr><td><code>/lester/imu/data</code></td><td>sensor_msgs/Imu</td><td>17/17 (~200 Hz)</td><td>Filtered MicroStrain 3DM-GX5-AHRS IMU data. A first orientation covariance entry of -1 means orientation is unavailable.</td></tr>
          <tr><td><code>/lester/imu/data_raw</code></td><td>sensor_msgs/Imu</td><td>6/17 (2024 only, ~35 Hz)</td><td>Sampled raw messages have one extra byte and fail strict ROS 1 decoding. The separate <code>/lester/imu/embedded/data</code> topic decoded in these samples.</td></tr>
          <tr><td><code>/lester/imu/mag</code></td><td>sensor_msgs/MagneticField</td><td>6/17 (2024 only, ~35 Hz)</td><td>Embedded Warthog magnetometer data (April 2024). Sampled messages have one extra byte and fail strict ROS 1 decoding.</td></tr>
          <tr><td><code>/lester/imu/embedded/mag</code></td><td>sensor_msgs/MagneticField</td><td>11/17 (2025 only, ~35 Hz)</td><td>Embedded Warthog magnetometer data (January 2025). Sampled messages have one extra byte and fail strict ROS 1 decoding.</td></tr>
          <tr><td><code>/lester/odom</code></td><td>nav_msgs/Odometry</td><td>17/17 (~200 Hz)</td><td>Fused platform odometry</td></tr>
          <tr><td><code>/lester/pose</code></td><td>geometry_msgs/PoseStamped</td><td>17/17 (~200 Hz)</td><td>Fused platform pose</td></tr>
          <tr><td><code>/lester/warthog_velocity_controller/odom</code></td><td>nav_msgs/Odometry</td><td>17/17 (~20 Hz)</td><td>Wheel odometry from the Warthog velocity controller</td></tr>
          <tr><td><code>/lester/joint_states</code></td><td>sensor_msgs/JointState</td><td>17/17 (~70 Hz)</td><td>Warthog wheel joint positions and velocities</td></tr>
          <tr><td><code>/lester/rc_teleop/cmd_vel</code></td><td>geometry_msgs/Twist</td><td>17/17 (~16 Hz)</td><td>RC teleoperation velocity command input</td></tr>
          <tr><td><code>/lester/left_drive/status/battery_current</code></td><td>std_msgs/Float64</td><td>17/17 (~1 Hz)</td><td>Left drive battery current</td></tr>
          <tr><td><code>/lester/left_drive/status/battery_voltage</code></td><td>std_msgs/Float64</td><td>17/17 (~1 Hz)</td><td>Left drive battery voltage</td></tr>
          <tr><td><code>/lester/right_drive/status/battery_current</code></td><td>std_msgs/Float64</td><td>17/17 (~1 Hz)</td><td>Right drive battery current</td></tr>
          <tr><td><code>/lester/right_drive/status/battery_voltage</code></td><td>std_msgs/Float64</td><td>17/17 (~1 Hz)</td><td>Right drive battery voltage</td></tr>
          <tr><td><code>/tf</code></td><td>tf2_msgs/TFMessage</td><td>17/17 (~260 Hz)</td><td>Dynamic coordinate transforms</td></tr>
          <tr><td><code>/tf_static</code></td><td>tf2_msgs/TFMessage</td><td>17/17</td><td>Static transforms (use <code>calib_2024.yaml</code> / <code>calib_2025.yaml</code> for Radar and RTK GPS)</td></tr>
        </tbody>
      </table>
    </div>
  </div>
</section>
