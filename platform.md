---
layout: default
title: Platform
permalink: /platform/
---

<section class="page-hero">
  <div class="wrap page-hero__grid">
    <div>
      <p class="eyebrow">Recording platform</p>
      <h1>Field data captured from an off-road UGV.</h1>
      <p>The dataset was collected using a Clearpath Robotics Warthog equipped with LiDAR, RGB cameras, thermal imaging, radar, inertial sensing, and RTK GPS for synchronized multimodal perception in unstructured terrain.</p>
      <a class="button" href="https://clearpathrobotics.com/warthog-unmanned-ground-vehicle-robot/">View Warthog Platform</a>
    </div>
    <figure class="image-frame">
      <img src="{{ '/images/3D_arl.png' | relative_url }}" alt="3D scan of the Great Outdoors Dataset sensor setup">
      <figcaption class="caption">3D scan of the sensor setup.</figcaption>
    </figure>
  </div>
</section>

<section class="section">
  <div class="wrap">
    <div class="section-head">
      <div>
        <p class="eyebrow">Sensor setup</p>
        <h2>Complementary sensing for difficult outdoor conditions.</h2>
      </div>
      <p>Each sensor stream contributes a different view of the environment, from dense geometry and visual appearance to thermal contrast, radar returns, and precise vehicle motion.</p>
    </div>
    <div class="sensor-grid">
      <div class="card sensor-card">
        <h3>64-channel LiDAR</h3>
        <p><a href="https://ouster.com/products/os1-lidar-sensor">Ouster OS1</a> point clouds for 3D geometry and semantic segmentation.</p>
      </div>
      <div class="card sensor-card">
        <h3>RGB cameras</h3>
        <p>Three <a href="https://www.baslerweb.com/en/products/cameras/area-scan-cameras/ace/aca1920-50gc/">Basler acA1920-50gc</a> cameras with Edmund Optics 16mm lenses.</p>
      </div>
      <div class="card sensor-card">
        <h3>Thermal camera</h3>
        <p><a href="https://www.flir.com/products/boson/?model=20640A032&amp;vertical=lwir&amp;segment=oem">FLIR Boson 640</a> long-wave infrared imagery for low-visibility conditions.</p>
      </div>
      <div class="card sensor-card">
        <h3>INS and GPS</h3>
        <p><a href="http://www.microstrain.com/inertial-sensors/3dm-gx5-25">MicroStrain 3DM-GX5-AHRS</a> for motion and orientation measurements.</p>
      </div>
      <div class="card sensor-card">
        <h3>2D mmWave radar</h3>
        <p><a href="https://navtechradar.com/radar-solutions/radar-for-intelligent-transport-solutions/clearway-technical-specification/">Navtech CTS350-X</a> radar data for robust perception in adverse conditions.</p>
      </div>
      <div class="card sensor-card">
        <h3>RTK GPS</h3>
        <p><a href="https://www.sparkfun.com/products/19984">SparkFun RTK Facet</a> positioning for precise geolocation.</p>
      </div>
    </div>
  </div>
</section>

<section class="section">
  <div class="wrap">
    <div class="section-head">
      <div>
        <p class="eyebrow">Sensor calibration</p>
        <h2>Extrinsics, time offsets, and radar format.</h2>
      </div>
      <p>Physical mounting changed between the April 2024 and January 2025 campaigns. All extrinsics below are expressed relative to the Ouster OS1-64 LiDAR frame (<code>lester/ouster_center_link</code>, X forward, Y left, Z up). All January 2025 runs share the same physical mounting; <code>*_newcal.bag</code> files contain updated camera <code>/tf_static</code> transforms.</p>
    </div>
    <div class="table-wrap">
      <table>
        <thead>
          <tr>
            <th>Campaign</th>
            <th>Sensor</th>
            <th>Translation <code>[x, y, z]</code> (m)</th>
            <th>Rotation <code>[r, p, y]</code> (deg)</th>
            <th>Time offset <code>dt</code> (s)</th>
            <th>YAML</th>
          </tr>
        </thead>
        <tbody>
          <tr>
            <td><strong>2024</strong></td>
            <td>Navtech CTS350-X Radar (<code>T_lidar_radar</code>)</td>
            <td><code>[-0.346, +0.210, -0.150]</code></td>
            <td><code>[0.00, 0.00, -0.95]</code></td>
            <td><code>-0.327</code> (Oxford PNG sweep-start from filename) / <code>-0.077</code> (raw FFT)</td>
            <td><a href="{{ '/calibration/calib_2024.yaml' | relative_url }}" download>calib_2024.yaml</a></td>
          </tr>
          <tr>
            <td><strong>2024</strong></td>
            <td>SparkFun RTK Facet GPS (<code>/lester/fix</code>)</td>
            <td><code>[+0.194, +0.452, -0.195]</code></td>
            <td>Lever arm only</td>
            <td><code>-0.212</code> (<code>t_lidar = t_gps + dt</code>)</td>
            <td><a href="{{ '/calibration/calib_2024.yaml' | relative_url }}" download>calib_2024.yaml</a></td>
          </tr>
          <tr>
            <td><strong>2025</strong></td>
            <td>Navtech CTS350-X Radar (<code>T_lidar_radar</code>)</td>
            <td><code>[-0.524, +0.219, -0.150]</code></td>
            <td><code>[0.00, 0.00, +0.53]</code></td>
            <td><code>-0.336</code> (Oxford PNG sweep-start from filename) / <code>-0.086</code> (raw FFT)</td>
            <td><a href="{{ '/calibration/calib_2025.yaml' | relative_url }}" download>calib_2025.yaml</a></td>
          </tr>
          <tr>
            <td><strong>2025</strong></td>
            <td>SparkFun RTK Facet GPS (<code>/lester/fix</code>)</td>
            <td><code>[-0.043, +0.367, -0.738*]</code></td>
            <td>Lever arm only</td>
            <td><code>-0.191</code> (<code>t_lidar = t_gps + dt</code>)</td>
            <td><a href="{{ '/calibration/calib_2025.yaml' | relative_url }}" download>calib_2025.yaml</a></td>
          </tr>
        </tbody>
      </table>
    </div>
    <p class="caption" style="margin-top: 1rem;">
      <strong>Oxford Polar Radar PNG specification:</strong> Each PNG is <code>400 &times; 6011</code> uint8: 11 Oxford header bytes (columns <code>0:8</code> store per-azimuth little-endian <code>uint64</code> timestamps in microseconds on synced Hugging Face archives; columns <code>8:10</code> store little-endian <code>uint16</code> encoder ticks in <code>[0, 5600)</code>; column <code>10</code> is valid flag <code>255</code> = valid, <code>0</code> = dropped azimuth) followed by <code>6000</code> range bins at <code>0.0438 m/bin</code>. Azimuth scans clockwise chronologically (<code>0.25 s/rev</code>), and filenames encode sweep-end timestamps in microseconds. Apply full SE(3) rotational + translational motion compensation across the 0.25 s sweep using <code>t_lidar(row_i) = t_png + dt_png + (i / 399) * 0.25</code> (where <code>dt_png</code> is <code>oxford_png_sweep_start_offset_s</code>). Pre-synced archives are hosted on Hugging Face; for raw ROS bags with drifted timestamps, use the <a href="{{ '/calibration/radar_timestamp_sync.zip' | relative_url }}" download>radar timestamp sync CSVs</a>. (*Vertical GPS <code>tz</code> is weakly observable on flat terrain; physical mounting is ~0.30 m below the LiDAR.)
    </p>
  </div>
</section>

<section class="section section--paper">
  <div class="wrap">
    <div class="section-head">
      <div>
        <p class="eyebrow">Platform imagery</p>
        <h2>Vehicle and sensor views.</h2>
      </div>
    </div>
    <div class="media-pair">
      <figure class="image-frame">
        <img src="{{ '/images/sensor_setup.png' | relative_url }}" alt="Sensor layout illustration">
        <figcaption class="caption">Sensor setup illustration.</figcaption>
      </figure>
      <figure class="image-frame">
        <img src="{{ '/images/on_field_image.jpg' | relative_url }}" alt="Warthog platform in the field">
        <figcaption class="caption">Warthog platform during field collection.</figcaption>
      </figure>
    </div>
  </div>
</section>
