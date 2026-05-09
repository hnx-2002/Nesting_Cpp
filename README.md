排版下料

## Requirements

* CMake
* Visual Studio 2022+

## 项目结构简介

* assets中包含测试dxf文件，其中FastCAM子文件夹中的每个dxf文件含有多个零件，dazu子文件夹中的dxf文件与FastCAM类似，而每个文件还包含板材边界，标注-单零件文件夹为只包含单个零件的图纸示例，242012文件夹包含FastCAM文件夹中一个dxf文件的人工拆分结果，bpp242012.json为现阶段输入文件示例

* 第三方依赖在include文件夹中

* collision_detection主要含几何碰撞检测算法(quadtree, util, 基础几何模块geometry)、导入导出模块(io, probs/bpp/io)、
板材布局模块(entities, probs/bpp/entities)等

* lbf主要为启发式解构建算法，含main.cpp