---
layout: default
title: Annotation
permalink: /annotation/
---

<section class="page-hero">
  <div class="wrap page-hero__grid">
    <div>
      <p class="eyebrow">Semantic annotation</p>
      <h1>An ontology for off-road scene understanding.</h1>
      <p>The annotation taxonomy extends the foundation of the RELLIS-3D dataset with terrain and object classes that appear frequently in the Great Outdoors sequences, including gravel, mulch, and snow.</p>
      <div class="button-row">
        <a class="button" href="{{ '/images/go_semantic.svg' | relative_url }}">Open Ontology Image</a>
        <a class="button button--quiet" href="{{ '/download/' | relative_url }}">Download v2 Annotations</a>
        <a class="button button--quiet" href="https://github.com/{{ site.devkit.repository }}">go-devkit (GitHub)</a>
      </div>
    </div>
    <figure class="image-frame">
      <img src="{{ '/images/go_semantic.svg' | relative_url }}" alt="Great Outdoors Dataset ontology">
      <figcaption class="caption">Ontology definition for dataset labels.</figcaption>
    </figure>
  </div>
</section>

<section class="section">
  <div class="wrap">
    <div class="section-head">
      <div>
        <p class="eyebrow">Label set</p>
        <h2>Twenty-three classes for terrain, objects, and void regions.</h2>
      </div>
      <p>Released mask PNGs store sparse base IDs (<code>0..37</code>, shown in parentheses below), mapped to contiguous training indices (<code>0..22</code>) via <code>class_id_mapping.json</code> or <a href="https://github.com/{{ site.devkit.repository }}"><code>go-devkit</code></a>. Colorized preview masks (<code>masks_color/</code>) in Release v2 follow the unified RGB palette shown on the left border of each class.</p>
    </div>
    <ul class="class-grid" aria-label="Semantic classes">
      <li style="border-left-color: rgb(0, 0, 0);">Void (0)</li>
      <li style="border-left-color: rgb(127, 82, 32);">Dirt (1)</li>
      <li style="border-left-color: rgb(0, 102, 0);">Grass (3)</li>
      <li style="border-left-color: rgb(0, 255, 0);">Trees (4)</li>
      <li style="border-left-color: rgb(20, 153, 153);">Pole (5)</li>
      <li style="border-left-color: rgb(0, 128, 255);">Water (6)</li>
      <li style="border-left-color: rgb(20, 0, 230);">Sky (7)</li>
      <li style="border-left-color: rgb(255, 242, 0);">Vehicle (8)</li>
      <li style="border-left-color: rgb(245, 0, 135);">Object (9)</li>
      <li style="border-left-color: rgb(75, 75, 75);">Asphalt (10)</li>
      <li style="border-left-color: rgb(250, 20, 10);">Building (12)</li>
      <li style="border-left-color: rgb(102, 0, 0);">Log (15)</li>
      <li style="border-left-color: rgb(180, 135, 230);">Person (17)</li>
      <li style="border-left-color: rgb(110, 0, 200);">Fence (18)</li>
      <li style="border-left-color: rgb(255, 153, 204);">Bush (19)</li>
      <li style="border-left-color: rgb(170, 170, 170);">Concrete (23)</li>
      <li style="border-left-color: rgb(41, 121, 255);">Barrier (27)</li>
      <li style="border-left-color: rgb(125, 225, 215);">Puddle (31)</li>
      <li style="border-left-color: rgb(99, 66, 34);">Mud (33)</li>
      <li style="border-left-color: rgb(120, 35, 150);">Rubble (34)</li>
      <li style="border-left-color: rgb(128, 0, 255);">Mulch (35)</li>
      <li style="border-left-color: rgb(145, 145, 145);">Gravel (36)</li>
      <li style="border-left-color: rgb(240, 240, 240);">Snow (37)</li>
    </ul>
  </div>
</section>

<section class="section section--paper">
  <div class="wrap">
    <div class="section-head">
      <div>
        <p class="eyebrow">Release v2 splits &amp; quality</p>
        <h2>Route-aware sequence-disjoint benchmark splits.</h2>
      </div>
      <p>Release v2 packages (<code>annotations_v2/</code> on Hugging Face) enforce unified cross-modal session-disjoint splits across RGB, LWIR, refined LWIR, and captions (&ge; 300 s boundary; observed minimum cross-split gap &gt; 41 min), co-assign repeated-location runs to prevent viewpoint leakage, normalize all LWIR images to 1-channel grayscale (<code>L</code>), unify <code>masks_color/</code> palettes, and include 775 manually refined LWIR mask overrides. Legacy v1 archives remain preserved under <code>annotations/</code>.</p>
    </div>
    <div class="table-wrap">
      <table>
        <thead>
          <tr>
            <th>Package (Release v2)</th>
            <th>Train</th>
            <th>Val</th>
            <th>Test</th>
            <th>Total</th>
            <th>Notes</th>
          </tr>
        </thead>
        <tbody>
          <tr>
            <td><code>go_rgb_segmentation.zip</code></td>
            <td>2,050</td>
            <td>423</td>
            <td>311</td>
            <td>2,784</td>
            <td>RGB images, base-ID masks, unified <code>masks_color/</code></td>
          </tr>
          <tr>
            <td><code>go_lwir_segmentation.zip</code></td>
            <td>1,888</td>
            <td>419</td>
            <td>310</td>
            <td>2,617</td>
            <td>Uniform 1-ch <code>L</code> thermal PNGs, projected masks, unified <code>masks_color/</code></td>
          </tr>
          <tr>
            <td><code>go_lwir_segmentation_refined.zip</code></td>
            <td>453</td>
            <td>172</td>
            <td>150</td>
            <td>775</td>
            <td>Manually refined thermal mask overrides pairing 1-to-1 with LWIR images</td>
          </tr>
          <tr>
            <td><code>go_rgb_caption.zip</code></td>
            <td>1,031</td>
            <td>423</td>
            <td>311</td>
            <td>1,765</td>
            <td>Human-refined short &amp; long captions (100% coverage on val &amp; test)</td>
          </tr>
        </tbody>
      </table>
    </div>
  </div>
</section>

<section class="section">
  <div class="wrap">
    <div class="section-head">
      <div>
        <p class="eyebrow">Caption &amp; thermal refinement</p>
        <h2>Human-in-the-loop language and LWIR annotations.</h2>
      </div>
      <p>Language and thermal labels combine automated bootstrapping with human verification to scale multimodal supervision while preserving geometric and semantic accuracy.</p>
    </div>
    <div class="feature-grid">
      <div class="card feature">
        <div class="feature-accent"></div>
        <h3>Representative frames &amp; drafts</h3>
        <p>Dense sequences are subsampled with CLIP visual features, and Qwen2.5-72B drafts initial short and long captions summarizing terrain, objects, and navigability.</p>
      </div>
      <div class="card feature">
        <div class="feature-accent"></div>
        <h3>Human caption refinement</h3>
        <p>Annotators correct errors, remove hallucinations, and standardize descriptions across 1,765 off-road scenes for vision-language and multimodal learning.</p>
      </div>
      <div class="card feature">
        <div class="feature-accent"></div>
        <h3>Refined LWIR masks</h3>
        <p>Alongside 2,617 RGB-projected thermal masks, 775 frames include manually refined LWIR masks that tighten object boundaries and correct parallax drift; load automatically with <a href="https://github.com/{{ site.devkit.repository }}"><code>go-devkit</code></a>.</p>
      </div>
    </div>
  </div>
</section>

<section class="section section--paper">
  <div class="wrap">
    <div class="section-head">
      <div>
        <p class="eyebrow">Annotation examples</p>
        <h2>Paired RGB, projected LWIR, refined LWIR, and language labels.</h2>
      </div>
      <p>The same snowy off-road scene shown across all released annotation modalities, highlighting the boundary alignment improvement between projected and manually refined LWIR semantic masks.</p>
    </div>
    <div class="annotation-panel-grid">
      <figure class="image-frame">
        <img src="{{ '/images/annotation_examples/annotation_rgb_original.jpg' | relative_url }}" alt="Original RGB annotation sample">
        <figcaption class="caption">Original RGB image from a snowy off-road sequence near a utility building.</figcaption>
      </figure>
      <figure class="image-frame">
        <img src="{{ '/images/annotation_examples/annotation_rgb_label.png' | relative_url }}" alt="Semantic segmentation label map for RGB sample">
        <figcaption class="caption">Semantic segmentation label map (canonical ontology palette).</figcaption>
      </figure>
      <figure class="image-frame">
        <img src="{{ '/images/annotation_examples/annotation_rgb_overlay.jpg' | relative_url }}" alt="Semantic segmentation overlay on RGB sample">
        <figcaption class="caption">RGB image with semantic labels overlaid.</figcaption>
      </figure>
      <figure class="image-frame">
        <img src="{{ '/images/annotation_examples/annotation_lwir_original.jpg' | relative_url }}" alt="LWIR annotation sample">
        <figcaption class="caption">Paired 1-channel LWIR thermal image.</figcaption>
      </figure>
      <figure class="image-frame">
        <img src="{{ '/images/annotation_examples/annotation_lwir_overlay.jpg' | relative_url }}" alt="Projected semantic annotation overlay on LWIR sample">
        <figcaption class="caption">Projected semantic labels overlaid on the LWIR image.</figcaption>
      </figure>
      <figure class="image-frame">
        <img src="{{ '/images/annotation_examples/annotation_lwir_refined_overlay.jpg' | relative_url }}" alt="Manually refined semantic annotation overlay on LWIR sample">
        <figcaption class="caption">Manually refined LWIR semantic labels (<code>go_lwir_segmentation_refined.zip</code>).</figcaption>
      </figure>
    </div>
    <div class="card caption-example" style="margin-top: 1rem;">
      <span class="tag">Caption example</span>
      <h3>Short caption</h3>
      <p>Snow-covered trail with tire tracks leads toward a garage, flanked by bare trees and a utility pole under a clear sky.</p>
      <h3>Long caption</h3>
      <p>The scene shows uneven, snow-covered off-road terrain with tire tracks curving toward a gabled building with garage doors. A utility pole and leafless trees border the area, while the open snow field remains navigable with obstacle avoidance around the structure and pole.</p>
    </div>
  </div>
</section>

{% include go-mini.html %}

<section class="section">
  <div class="wrap">
    <div class="section-head">
      <div>
        <p class="eyebrow">Statistics</p>
        <h2>Release v2 split availability and class distributions.</h2>
      </div>
      <p>Updated statistics computed directly from the Release v2 route-aware sequence-disjoint packages, including RGB, projected LWIR, manually refined LWIR, and caption coverage.</p>
    </div>
    <div class="figure-grid">
      <figure class="image-frame">
        <img src="{{ '/images/annotation_availability.png' | relative_url }}" alt="Release v2 annotation availability statistics by split">
        <figcaption class="caption">Release v2 sample counts across train, val, and test splits (RGB, projected LWIR, refined LWIR, and captions).</figcaption>
      </figure>
      <figure class="image-frame">
        <img src="{{ '/images/class_distribution_image_count.png' | relative_url }}" alt="Release v2 image class distribution">
        <figcaption class="caption">Class distribution by image count across RGB, projected LWIR, and refined LWIR masks.</figcaption>
      </figure>
      <figure class="image-frame">
        <img src="{{ '/images/class_distribution_pixel_count.png' | relative_url }}" alt="Release v2 pixel class distribution">
        <figcaption class="caption">Class distribution by pixel count across RGB, projected LWIR, and refined LWIR masks.</figcaption>
      </figure>
      <figure class="image-frame">
        <img src="{{ '/images/caption_coverage.png' | relative_url }}" alt="Release v2 caption annotation coverage by split">
        <figcaption class="caption">Caption coverage by split in Release v2 (100% coverage on val and test).</figcaption>
      </figure>
    </div>
  </div>
</section>
