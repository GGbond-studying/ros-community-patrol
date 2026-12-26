---
name: gazebo-image-placard
description: Gazebo图片立牌与实体模型的制作流程、尺寸约定和检查方法。
---

# Gazebo模型制作流程

模型制作分为图片立牌和三维实体两种形式。placard使用图片面片与盒体碰撞，building_3d由Blender创建实体部件；三维网格可使用表面纹理，但不能用整张图片面片代替实体几何。

## 输入与输出

输入包括图片、宽度、厚度、高度、模型名和输出目录。尺寸换算为米，X/Y/Z依次表示宽、厚、高，原点位于模型底边中心。同名模型更新前保留原文件；未指定模型名时，立牌生成器按图片名确定名称。

输出应包含model.config、model.sdf、网格、纹理与材质。所有资源引用从模型目录解析，模型父目录进入GAZEBO_MODEL_PATH。制作命令和加载方式见同目录README.md。

## 依赖检查

在工作空间根目录运行：

```bash
python3 src/robot_simulation/skills/gazebo-image-placard/scripts/setup_dependencies.py --check
```

安装脚本主要面向Linux x86_64。--check只检查环境，--blender指定已有Blender，--with-gazebo用于检查或安装Gazebo，--json保存状态。省略--check可能下载缺少的工具；安装前按脚本选项确认环境与保存目录。实时Blender连接用于交互制作，后台建模可直接使用Blender命令行。

## 图片立牌

generate_gazebo_placard.py生成双面DAE、PNG纹理与盒体碰撞。--width、--thickness、--height分别控制X/Y/Z尺寸，--output-dir指定模型父目录，--overwrite更新已有模型。generate_person_models.py调用同一生成器批量处理项目人员素材，--force更新既有模型。

## 三维实体

按参考图建立部件，再检查世界坐标包围盒、底面Z=0、非流形边和退化面。导出采用Z_UP、unit=meter，visual网格scale为1 1 1。按外形使用一个或多个简单碰撞体，保持尺寸与原点一致。不可见背面和内部结构采用的假设应随模型说明保存。

## 完成检查

核对SDF、DAE及纹理引用，使用gz sdf -p或gz sdf -k检查解析，再打开独立Gazebo场景检查外观、位置与yaw。生成文件、解析成功和实际入场是三个不同阶段，只有场景中已加载模型才算完成显示检查。
