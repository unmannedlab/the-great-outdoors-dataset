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
      <strong>Radar timing.</strong> Each Oxford PNG has 400 clockwise azimuth rows and 6011 columns of bytes. Columns 8–9 encode little-endian encoder ticks in [0, 5600). Column 10 is 255 for a valid row and 0 for a missing packet. The remaining 6000 columns are range bins at 0.0438 m per bin. The first eight bytes can contain legacy data. Use the sweep-end filename in microseconds, converted to seconds, and the <a href="{{ '/calibration/radar_timestamp_sync.zip' | relative_url }}" download>sync CSVs</a> for original archives that need correction. Apply the mapping only once.
    </p>
    <p>For motion compensation use <code>t_lidar(i) = t_png + dt_png + (i / 399) * 0.25</code> with the campaign’s <code>oxford_png_sweep_start_offset_s</code> and a full SE(3) pose at each valid row. The 250 ms span is nominal. Missing sweeps can leave longer gaps. If an Oxford export already uses the LiDAR clock, its filename gives the LiDAR sweep end directly.</p>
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
