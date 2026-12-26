# Gazebo图片模型制作

本工具把图片和指定尺寸转换为Gazebo Classic模型。placard模式生成双面贴图立牌及盒体碰撞；building_3d模式通过Blender制作实体网格。两种方式分别使用图片面片和三维几何，制作前确定所需形式。

## 环境与尺寸

立牌生成需要Python 3.8以上和Pillow；实体模型还需Blender。Gazebo用于加载和检查生成结果。依赖检查入口为：

```bash
python3 src/robot_simulation/skills/gazebo-image-placard/scripts/setup_dependencies.py --check
```

尺寸以米为单位，X为宽度、Y为厚度、Z为高度。例如5 cm宽、5 mm厚、15 cm高，参数为0.05、0.005、0.15。模型原点位于底边中心。图片尺寸不能用于推断实际物理尺寸。

## 制作图片立牌

在工作空间根目录执行：

```bash
python3 src/robot_simulation/scripts/generate_gazebo_placard.py \
  --image /path/to/person.png \
  --width 0.05 --thickness 0.005 --height 0.15 \
  --name person_01 \
  --output-dir src/robot_simulation/models
```

生成目录包含model.config、model.sdf、DAE网格、PNG纹理和材质文件。PNG透明区域保留；无透明通道的图片生成不透明纹理。--name可省略，名称从图片文件名生成；--overwrite用于明确更新同名模型。

整套人员素材使用以下批量入口，更新已有模型时增加--force：

```bash
python3 src/robot_simulation/scripts/generate_person_models.py
```

批量入口读取项目的社区与非社区素材目录，默认尺寸为0.05×0.005×0.15 m。单张图片使用单图生成器即可。

## 实体模型与加载检查

实体模型需在Blender中创建各部件，检查包围盒、退化面与底面高度后，导出Z_UP、米制DAE。visual的scale保持1 1 1，碰撞体与网格尺寸及原点一致。单张图片未显示的背面和内部结构需记录建模假设。

gazebo_world.launch已把src/robot_simulation/models加入搜索路径。其他输出目录通过GAZEBO_MODEL_PATH指定父目录，world以model://person_01引用模型。解析检查为：

```bash
gz sdf -p src/robot_simulation/models/person_01/model.sdf
```

解析成功只说明文件结构可读，还需在Gazebo检查外观、尺寸和朝向。已经加载的模型需重新插入或重启场景才能显示文件更新。
