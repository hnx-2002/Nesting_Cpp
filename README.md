排版下料

## Requirements

* CMake
* Visual Studio 2022+

## 项目结构简介

* assets中包含测试dxf文件

* 第三方依赖在include文件夹中

* collision_detection主要含几何碰撞检测算法(quadtree, util, 基础几何模块geometry)、导入导出模块(io, probs/bpp/io)、
板材布局模块(entities, probs/bpp/entities)等

* lbf主要为启发式解构建算法，含main.cpp