# The Great Outdoors (GO) Multimodal Off-Road Dataset

<p align="center">
  <a href="https://www.tamu.edu/"><img src="images/tamu_logo.png" alt="Texas A&M University" height="72"></a>
  &nbsp;&nbsp;&nbsp;&nbsp;
  <a href="https://www.arl.army.mil/"><img src="images/arl_logo.png" alt="DEVCOM Army Research Laboratory" height="72"></a>
</p>

A multimodal off-road perception dataset collected with a Clearpath Robotics Warthog UGV, combining 64-channel Ouster LiDAR, multi-view RGB cameras, FLIR Boson LWIR thermal imagery, Navtech CTS350-X spinning mmWave radar, INS, and RTK GPS with 23-class semantic annotations and human-refined captions.

## Try GO-Mini

[Explore 12 scenes in your browser](https://unmannedlab.org/the-great-outdoors-dataset/mini/) · [Open in Colab](https://colab.research.google.com/github/maskjp/go-devkit/blob/v0.2.0/notebooks/01_thermal_labels.ipynb) · [Download GO-Mini (7.49 MB)](https://github.com/maskjp/go-devkit/releases/download/v0.2.0/go-mini-v2.zip)

Compare RGB and thermal images, masks and captions from six spring and six winter training scenes. Run all cells in the CPU notebook to see where manual corrections changed **7.32% of the pixels** in the first thermal frame. This measures agreement between two annotations on one frame.

For offline viewing, extract the [starter bundle (12.03 MB)](https://github.com/maskjp/go-devkit/releases/download/v0.2.0/go-mini-starter-0.2.0.zip) and open `go-demo/index.html`. For training and evaluation, use the [full v2 annotations](https://unmannedlab.org/the-great-outdoors-dataset/download/#v2-annotations).

## Links

- **Website & Documentation**: https://unmannedlab.github.io/the-great-outdoors-dataset/
- **Dataset (Hugging Face Bucket)**: https://huggingface.co/buckets/maskjp/the-great-outdoors-dataset
- **Python SDK, Benchmarks & Tools (`go-devkit`)**: https://github.com/maskjp/go-devkit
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
