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

<section class="section" id="calibration">
  <div class="wrap">
    <div class="section-head">
      <div>
        <p class="eyebrow">Sensor calibration</p>
        <h2>Extrinsics, time offsets, and radar format.</h2>
      </div>
      <p>The table gives the radar and GPS calibrations relative to the Ouster OS1-64 LiDAR frame (<code>lester/ouster_center_link</code>, X forward, Y left, Z up). Select the campaign first, then check the recording for camera and sensor plate transforms.</p>
    </div>
    <div class="notice" id="refined-calibration">
      <h3>Optional calibration for each recording</h3>
      <p>In go-devkit 0.6.0, use <code>Calibration.for_sequence(name, refined=True)</code> with the exact public bag ID. This applies a separate set of estimates to the campaign calibration shown below. Values marked <code>campaign</code> use a shared estimate when a recording could not support its own fit.</p>
      <p>The overlay covers three RGB cameras and the thermal camera, including focal lengths, timing and thermal row readout. It also provides radar position in the horizontal plane, yaw and range corrections, GPS antenna offsets, IMU rotation and sensor clocks. Add the time offset to the sensor stamp to obtain LiDAR point time. Apply camera row timing and IMU timing explicitly.</p>
      <p>Radar height and tilt, IMU position and accelerometer axes remain outside the fit. GPS antenna height is a separate estimate. April LiDAR row errors can affect alignment. Treat the fitted values as experimental.</p>
      <p><a href="{{ '/calibration/calib_refined.yaml' | relative_url }}" download>Download the YAML</a> · <a href="https://github.com/unmannedlab/go-devkit/blob/v0.6.1/README.md#fused-trajectories-and-sensor-calibration">Python examples</a> · <a href="{{ '/download/' | relative_url }}#trajectories">Fused poses</a></p>
    </div>
    <details class="refinement-checks">
      <summary>How did alignment change with the refined calibration?</summary>
      <p>These checks reuse observations from calibration. They describe consistency with the sensor data. They cannot establish absolute accuracy or validate the fused trajectories independently.</p>
      <div class="table-wrap">
        <table>
          <thead><tr><th>Measurement</th><th>Recordings</th><th>Baseline</th><th>Refined</th><th>Recordings improved</th></tr></thead>
          <tbody>
            <tr><td>Left RGB track error (px)</td><td>17</td><td>5.09</td><td>2.39</td><td>17</td></tr>
            <tr><td>Right RGB track error (px)</td><td>17</td><td>5.44</td><td>2.38</td><td>17</td></tr>
            <tr><td>Rear RGB track error (px)</td><td>16</td><td>5.96</td><td>1.72</td><td>16</td></tr>
            <tr><td>Thermal track error (px)</td><td>17</td><td>8.10</td><td>2.34</td><td>17</td></tr>
            <tr><td>Radar returns within 20 cm (%)</td><td>16</td><td>44.05</td><td>74.56</td><td>16</td></tr>
            <tr><td>GPS horizontal residual (cm)</td><td>17</td><td>8.38</td><td>8.46</td><td>11</td></tr>
          </tbody>
        </table>
      </div>
      <p>The baseline and refined columns report medians across recordings. Camera errors measure how far a projected LiDAR point lands from the same tracked image feature one second later. Radar measures the share of returns near the LiDAR map, where higher is better. The radar comparison includes changes to row timing and masking. GPS reports the median horizontal RMS residual in aligned 20-second windows. For comparison, the baseline uses a radar clock fitted on separate sweeps and a 72 ms GPS adjustment to the LiDAR point clock. The rear camera and radar each lacked a usable comparison on one recording.</p>
      <p><a href="{{ '/calibration/refinement_checks.csv' | relative_url }}" download>Download the per-recording checks (CSV)</a></p>
    </details>
    <p><strong>January 2025.</strong> Find the exact bag filename under <code>source_bags</code> in <code>tf_profiles</code>. Combine the selected profile’s <code>tf_static_from_bags</code> entries with the shared entries at the top level. Use the same profile’s sensor plate values for radar and GPS. Original and <code>_newcal</code> versions of the same run have different camera poses.</p>
    <p>All five January 24 <code>_newcal</code> bags share the same ten published static transforms, including the thermal camera mount. LiDAR and image comparisons favor the updated front stereo mounts. The same tests could not reliably distinguish the rear or thermal mounts from their earlier values. The January 23 recordings at 16:57 and 17:19 report a different Ouster origin. We have not established whether the sensor moved.</p>
    <div class="button-row">
      <a class="button" href="{{ '/calibration/demo/' | relative_url }}">Compare LiDAR projections</a>
      <a class="button button--quiet" href="https://github.com/{{ site.devkit.repository }}/blob/v{{ site.devkit.version }}/notebooks/02_calibration.ipynb">View the calibration notebook</a>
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
      <strong>Radar timing.</strong> Each Oxford PNG has 400 clockwise azimuth rows and 6011 columns of bytes. Columns 8–9 encode little-endian encoder ticks in [0, 5600). Column 10 stores a validity flag. Some packet losses left stale rows marked valid. Use <code>RadarArchive</code> and <code>scan.valid_azimuths</code> with the new row tables. The remaining 6000 columns are range bins at 0.0438 m per bin. The first eight bytes can contain legacy data. If measured row times are unavailable, use the sweep-end filename in microseconds, converted to seconds, and the <a href="{{ '/calibration/radar_timestamp_sync.zip' | relative_url }}" download>sync CSVs</a> for original archives that need correction. Apply the mapping only once.
    </p>
    <p>For motion compensation use <code>scan.row_timestamps_lidar(calib)</code>. For nominal timing only, use <code>t_lidar(i) = t_png + dt_png + (i / 399) * 0.25</code> with the campaign’s <code>oxford_png_sweep_start_offset_s</code> and a full SE(3) pose at each valid row. The 250 ms span is nominal. Missing sweeps can leave longer gaps. If an Oxford export already uses the LiDAR clock, its filename gives the LiDAR sweep end directly.</p>
    <p><strong>Calibration limits.</strong> The vertical GPS lever arm (*) is weakly constrained on flat terrain. The radar cross-validation figures describe earlier experiments. Both final fits include a recording listed as held out in those experiments. Use separate data to test accuracy.</p>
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
