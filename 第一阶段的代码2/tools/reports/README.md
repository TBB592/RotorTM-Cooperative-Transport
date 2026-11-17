# 报告与图表分析工具

- build_project_report.py：读取11月10日现有实验，生成项目进度报告的Markdown和内嵌图片HTML，不运行飞行仿真。
- analyze_error_peaks.py：读取指定两圈实验，定位峰谷并生成位置对应图、Markdown和JSON，不修改原始CSV。

这两个工具当前固定引用特定日期的实验目录，属于可复核的专项分析脚本，不是通用批量分析入口。使用Windows现有科研Python环境，需numpy、scipy、matplotlib；报告生成另需markdown。生成文件落在工程报告目录。不要把它们当作启动RotorTM的入口。
