# 红绿灯验证集离线识别结果

生成日期：2026-11-30（Asia/Shanghai）

- 输入：`traficclight/val`，575 张 JPG。
- 输出：本目录同名 JPG，不覆盖原图。
- 模型：`2025_7_24_fp16.engine`。
- engine SHA-256：`0239cafccf2264fd43efc014fbf3a4aaec15930df46312d50aed6377ce78c05c`。
- 类别：`0=RED，1=GREEN`。
- 置信度阈值：`0.5`。
- ROI：整图 `[0,0,1,1]`。

结果统计：

| 最终状态 | 图片数 |
|---|---:|
| RED | 33 |
| GREEN | 13 |
| UNKNOWN | 529 |
| 合计 | 575 |

每个置信度不低于阈值的有效候选都绘制识别框、类别和置信度。整帧没有合格候选时，图片左上角显示 `OVERALL UNKNOWN confidence=0.000`。

逐图结构化结果位于 `results.csv`，包含最终状态、最终框、全部候选 JSON、图片尺寸和推理耗时。批次配置、性能和统计位于 `summary.json`。

这些统计是模型输出分布，不是准确率。当前目录没有配套人工真值标注，无法据此计算 precision、recall、mAP 或红绿混淆率。
