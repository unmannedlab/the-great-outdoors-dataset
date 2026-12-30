# The Great Outdoors (GO) Multimodal Off-Road Dataset

<p align="center">
  <a href="https://www.tamu.edu/"><img src="images/tamu_logo.png" alt="Texas A&M University" height="72"></a>
  &nbsp;&nbsp;&nbsp;&nbsp;
  <a href="https://www.arl.army.mil/"><img src="images/arl_logo.png" alt="DEVCOM Army Research Laboratory" height="72"></a>
</p>

A multimodal off-road perception dataset collected with a Clearpath Robotics Warthog UGV, combining 64-channel Ouster LiDAR, multi-view RGB cameras, FLIR Boson LWIR thermal imagery, Navtech CTS350-X spinning mmWave radar, INS, and RTK GPS with 23-class semantic annotations and human-refined captions.

## Continuous trajectories for all 17 recordings

[Interactive viewer](https://unmannedlab.org/the-great-outdoors-dataset/trajectories/continuous/) · [Download v4.2.0 (18.1 MB)](https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset/resolve/trajectories/v4.2.0/GO_continuous_v4.2.0.zip) · [SHA-256](https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset/resolve/trajectories/v4.2.0/GO_continuous_v4.2.0.zip.sha256)

Run `go-devkit download --task continuous --out ./go_data` with [go-devkit 0.6.2](https://github.com/unmannedlab/go-devkit/releases/tag/v0.6.2). The archive includes one continuous CSV and TUM per recording. It preserves 160,157 original V4 estimates and adds 12,857 flagged poses, including the Route 1 extension. Keep `poses.csv` to identify sources and warnings. The reconstructed sections can drift. Use these estimates only for visualization and development. Scoring is disabled.

## Fused trajectories and per-recording calibration

[View all 17 routes](https://unmannedlab.org/the-great-outdoors-dataset/trajectories/) · [Download v4.0.0 (79 MB)](https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset/resolve/trajectories/v4.0.0/GO_trajectories_v4.0.0.zip) · [SHA-256](https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset/resolve/trajectories/v4.0.0/GO_trajectories_v4.0.0.zip.sha256) · [Optional sensor calibration](https://unmannedlab.org/the-great-outdoors-dataset/platform/#refined-calibration)

With [go-devkit 0.6.2](https://github.com/unmannedlab/go-devkit/releases/tag/v0.6.2), run `go-devkit download --task trajectories --out ./go_data`. Open `OPEN.html` in the printed folder. The archive includes 160,157 estimated poses across both campaigns. The reader selects the preview subset by default. Keep gaps open and use these experimental poses for qualitative analysis only. Benchmark scoring is disabled.

**Route 1 morning** · [View the continuous track](https://unmannedlab.org/the-great-outdoors-dataset/trajectories/route1/) · [Download the optional v4.1.0 companion](https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset/resolve/trajectories/v4.1.0/GO_route1_continuous_v4.1.0.zip) · [SHA-256](https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset/resolve/trajectories/v4.1.0/GO_route1_continuous_v4.1.0.zip.sha256)

Run `go-devkit download --task route1-continuous --out ./go_data` for the separate 31 min 11 s reconstruction. It preserves all 6,845 original poses and fills outages with flagged estimates. Use `poses.csv` to distinguish sources. The last 181 seconds have no further radar map constraints. All scoring remains disabled.

Use `Calibration.for_sequence(name, refined=True)` to opt in to the camera, radar, GPS and IMU estimates. The original campaign files remain the defaults. See the [reader and calibration examples](https://github.com/unmannedlab/go-devkit/blob/v0.6.2/README.md#fused-trajectories-and-sensor-calibration).

## Try GO-Mini

[Explore 12 scenes in your browser](https://unmannedlab.org/the-great-outdoors-dataset/mini/) · [Open in Colab](https://colab.research.google.com/github/unmannedlab/go-devkit/blob/v0.6.2/notebooks/01_thermal_labels.ipynb) · [Download GO-Mini (7.49 MB)](https://github.com/unmannedlab/go-devkit/releases/download/v0.6.2/go-mini-v2.zip)

Compare RGB and thermal images, masks and captions from six spring and six winter training scenes. Run all cells in the CPU notebook to see where manual corrections changed **7.32% of the pixels** in the first thermal frame. This measures agreement between two annotations on one frame.

For offline viewing, extract the [starter bundle (about 24 MB)](https://github.com/unmannedlab/go-devkit/releases/download/v0.6.2/go-mini-starter-0.6.2.zip) and open `go-demo/index.html`. For training and evaluation, use the [full v2 annotations](https://unmannedlab.org/the-great-outdoors-dataset/download/#v2-annotations).

## Links

- **Website & Documentation**: https://unmannedlab.github.io/the-great-outdoors-dataset/
- **Dataset (Hugging Face Bucket)**: https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset
- **Python SDK, Benchmarks & Tools (`go-devkit`)**: https://github.com/unmannedlab/go-devkit
- **Paper (IEEE IV 2026)**: [DOI: 10.1109/IV66570.2026.11623979](https://doi.org/10.1109/IV66570.2026.11623979) ([arXiv:2501.19274](https://arxiv.org/abs/2501.19274))

## Citation

If you use The Great Outdoors Dataset or `go-devkit`, please cite:

```bibtex
@INPROCEEDINGS{11623979,
  author={Jiang, Peng and Viswanath, Kasi and Nagariya, Akhil and Chustz, George and Wigness, Maggie and Osteen, Philip and Overbye, Timothy and Ellis, Christian and Quang, Long and Huang, Jia and Saripalli, Srikanth},
  booktitle={2026 IEEE Intelligent Vehicles Symposium (IV)},
  title={GO: The Great Outdoors Multimodal Dataset},
  year={2026},
  volume={},
  number={},
  pages={1496-1502},
  keywords={Modeling;Roads;Training;Image sensors;Printing;Radar;Testing;Cameras;Conferences;Labeling;Off-road Ground Robotics;Radar;Navigation;Semantic Segmentation},
  doi={10.1109/IV66570.2026.11623979}
}
```

## License

- **Dataset**: Creative Commons Attribution-NonCommercial-ShareAlike 3.0 Unported (CC BY-NC-SA 3.0).
- **Devkit (`go-devkit`)**: Apache License 2.0.
