# 生成的数据集

该目录的图片和标签由脚本生成或人工复核，不进入Git。YOLO标签格式：

```text
class_id x_center y_center width height
```

所有坐标归一化到0至1，当前唯一类别为`0 steel_ball`。无球负样本允许不存在同名
标签文件，也允许存在空标签文件。

