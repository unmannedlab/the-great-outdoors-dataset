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

<section class="section section--notice">
  <div class="wrap">
    <div class="notice">
      <strong>Dataset notes &amp; known issues:</strong>
      (1) The 2024 dataset contains partial LiDAR data loss.
      (2) Sensor mounting changed between <code>2024</code> and <code>2025</code> (<code>ouster_center_link</code> moved); all January 2025 sequences share the same physical rig, with <code>*_newcal.bag</code> containing updated camera <code>/tf_static</code> transforms. Use the two calibration files below (<code>calib_2024.yaml</code>, <code>calib_2025.yaml</code>) for LiDAR&harr;Radar and LiDAR&harr;RTK GPS.
      (3) Navtech radar header timestamps in raw ROS bags drifted on <code>2025-01-23-*</code>, <code>tamu_full_high_speed_run_1</code>, <code>morning_run_2</code>, and slightly on <code>route1_morning</code> (and Jan 23 morning bags <code>11-44-47</code>, <code>12-37-23</code>, <code>12-43-56</code> have partial radar packet loss). All 16 Oxford polar radar archives hosted on Hugging Face are already re-stamped with verified 250 ms sweep timing; for raw ROS bag replay, use the synced timestamp CSV package below or ROS bag receive times (<code>bag_time</code>) for <code>/Navtech/FFTData</code>.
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
        <p>JSON manifest with raw bag, radar, calibration, and annotation links for scripted downloads.</p>
        <a class="button" href="{{ '/google_link.json' | relative_url }}" download>Download JSON</a>
      </article>
      <article class="card download-card">
        <span class="tag">Hugging Face</span>
        <h3>Hugging Face Bucket</h3>
        <p>Browse or sync dataset files directly via CLI: <code>hf buckets sync hf://buckets/maskjp/the-great-outdoors-dataset ./go_dataset</code></p>
        <a class="button" href="https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset">Open Bucket</a>
      </article>
      <article class="card download-card">
        <span class="tag">Python SDK &amp; CLI (Apache-2.0)</span>
        <h3>Great Outdoors Devkit</h3>
        <p>Official Python toolkit (<code>go-devkit</code>) for downloading, calibration transforms, radar timestamp syncing, KITTI/Oxford/MCAP export, benchmark evaluation, and AI agent skills/MCP: <code>pip install git+https://github.com/maskjp/go-devkit.git</code></p>
        <a class="button" href="https://github.com/maskjp/go-devkit">Open GitHub</a>
      </article>
    </div>
  </div>
</section>

<section class="section section--paper">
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
        <p>Unified LiDAR&harr;Radar, LiDAR&harr;RTK GPS (<code>/lester/fix</code>), time offsets, and updated camera <code>/tf_static</code> for all Jan 2025 bags.</p>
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
            <a class="button" href="{{ trajectory.download_url }}">Download Bag</a>
            {% else %}
            <span class="button button--disabled" aria-disabled="true">No Bag Link</span>
            {% endif %}
            {% if trajectory.radar_download_url %}
            <a class="button button--quiet" href="{{ trajectory.radar_download_url }}">Download Radar</a>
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
            <a class="button" href="{{ trajectory.download_url }}">Download Bag</a>
            {% else %}
            <span class="button button--disabled" aria-disabled="true">No Bag Link</span>
            {% endif %}
            {% if trajectory.radar_download_url %}
            <a class="button button--quiet" href="{{ trajectory.radar_download_url }}">Download Radar</a>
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
      <p>The raw ROS bag includes navigation, imaging, radar, LiDAR, command, and transform topics.</p>
    </div>
    <div class="table-wrap">
      <table>
        <thead>
          <tr>
            <th>Topic name</th>
            <th>Message type</th>
            <th>Description</th>
          </tr>
        </thead>
        <tbody>
          <tr><td>/Navtech/FFTData</td><td>nav_ross/HighPrecisionFFTData</td><td>Navtech CTS350-X radar FFT azimuth data (400 azimuths/rev, 6000 bins @ 0.0438 m/bin, 4 Hz, CW)</td></tr>
          <tr><td>/Navtech/Configuration_Topic</td><td>nav_ross/nav_msg</td><td>Navtech radar configuration metadata (range resolution, encoder size 5600, rotation rate)</td></tr>
          <tr><td>/lester/fix</td><td>sensor_msgs/NavSatFix</td><td>4 Hz RTK GPS fix from the SparkFun RTK Facet receiver (present in all bags; primary GPS topic)</td></tr>
          <tr><td>/lester/imu/data</td><td>sensor_msgs/Imu</td><td>Filtered IMU data from the embedded Warthog IMU</td></tr>
          <tr><td>/lester/imu/data_raw</td><td>sensor_msgs/Imu</td><td>Raw IMU data from the embedded Warthog IMU</td></tr>
          <tr><td>/img_node/intensity_image</td><td>sensor_msgs/Image</td><td>Intensity image generated by the Ouster LiDAR</td></tr>
          <tr><td>/lester/imu/mag</td><td>sensor_msgs/MagneticField</td><td>Raw magnetic field data from the embedded Warthog IMU</td></tr>
          <tr><td>/lester/lidar_points</td><td>sensor_msgs/PointCloud2</td><td>10 Hz point cloud data from the Ouster OS1-64 LiDAR (frame: <code>lester/ouster_center_link</code>)</td></tr>
          <tr><td>/lester/odom</td><td>nav_msgs/Odometry</td><td>Fused platform odometry (~200 Hz)</td></tr>
          <tr><td>/lester/ouster_center/imu</td><td>sensor_msgs/Imu</td><td>Raw IMU data from the embedded Ouster LiDAR IMU (100 Hz)</td></tr>
          <tr><td>/lester/lwir_front/camera_info</td><td>sensor_msgs/CameraInfo</td><td>Intrinsics of the thermal camera</td></tr>
          <tr><td>/lester/lwir_front/image_rect/compressed</td><td>sensor_msgs/CompressedImage</td><td>Compressed thermal image stream</td></tr>
          <tr><td>/lester/stereo_left/camera_info</td><td>sensor_msgs/CameraInfo</td><td>Left RGB camera intrinsics</td></tr>
          <tr><td>/lester/stereo_left/image_rect_color/compressed</td><td>sensor_msgs/CompressedImage</td><td>Compressed image stream from the left RGB camera</td></tr>
          <tr><td>/lester/stereo_right/camera_info</td><td>sensor_msgs/CameraInfo</td><td>Right RGB camera intrinsics</td></tr>
          <tr><td>/lester/stereo_right/image_rect_color/compressed</td><td>sensor_msgs/CompressedImage</td><td>Compressed image stream from the right RGB camera</td></tr>
          <tr><td>/lester/rear_center/camera_info</td><td>sensor_msgs/CameraInfo</td><td>Rear center RGB camera intrinsics</td></tr>
          <tr><td>/lester/rear_center/image_rect_color/compressed</td><td>sensor_msgs/CompressedImage</td><td>Compressed image stream from the rear RGB camera</td></tr>
          <tr><td>/lester/ublox/fix</td><td>sensor_msgs/NavSatFix</td><td>1 Hz standard u-blox GPS fix (absent in some Jan 23 bags; use <code>/lester/fix</code> for RTK GPS)</td></tr>
          <tr><td>/lester/right_drive/status/battery_current</td><td>std_msgs/Float64</td><td>Right drive battery current</td></tr>
          <tr><td>/lester/right_drive/status/battery_voltage</td><td>std_msgs/Float64</td><td>Right drive battery voltage</td></tr>
          <tr><td>/lester/left_drive/status/battery_current</td><td>std_msgs/Float64</td><td>Left drive battery current</td></tr>
          <tr><td>/lester/left_drive/status/battery_voltage</td><td>std_msgs/Float64</td><td>Left drive battery voltage</td></tr>
          <tr><td>/lester/rc_teleop/cmd_vel</td><td>geometry_msgs/Twist</td><td>RC input command to the Warthog</td></tr>
          <tr><td>/tf</td><td>tf2_msgs/TFMessage</td><td>Dynamic transforms</td></tr>
          <tr><td>/tf_static</td><td>tf2_msgs/TFMessage</td><td>Static transforms (use <code>calib_2024.yaml</code> / <code>calib_2025.yaml</code> for Radar and RTK GPS)</td></tr>
        </tbody>
      </table>
    </div>
  </div>
</section>
