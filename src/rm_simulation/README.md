# 仿真资产目录

`src/rm_simulation/` 保留一个外层域目录 `rm_sim/`（原 `rm_simulation/` 的改名），
下面再按“模型 / 环境 / 插件”分类。包名仍由各包 `package.xml` 决定；
`colcon` 递归查找 `package.xml`，目录归类不影响构建。

```
src/rm_simulation/
├── README.md
└── rm_sim/
    ├── robot_models/     机器人模型（只放机器人描述、mesh、URDF/xacro）
    │   ├── chassis_description/      起伏底盘（4 轮）模型 + mecanum 插件
    │   └── robot11_description/      包名 robot11；用户哨兵 12 个 STL + 碰撞替代件
    ├── sensor_models/    传感器模型（只放传感器本体/插件）
    │   ├── livox_laser_simulation_RO2/   包名 ros2_livox_simulation；Gazebo Classic Mid360
    │   └── rm_livox_gz_sim/              Gazebo Fortress Mid360 后端 + bridge
    ├── sim_env/          场地与仿真环境
    │   └── hzmi_rm_simulation/           world、场景 launch、测量参数、默认场景模型
    └── sim_plugins/      仿真底层插件
        └── rm_gz_planar_move/            Fortress 平面运动插件
```

注意：

- `robot11_description/` 的**包名是 `robot11`**（URDF 中写死 `package://robot11/...`），
  不能按目录名当成包名。
- `livox_laser_simulation_RO2/` 的**包名是 `ros2_livox_simulation`**。
- `hzmi_rm_simulation` 是“场地/环境”包，不是机器人模型包；它仍带默认场景用的
  `urdf/simulation_waking_robot.xacro` 与测量外参，机器人模型槽位在
  `rm_nav_bringup/urdf/` 中由 `robot:=` 选择。
- `rm_gz_planar_move` 只负责 Fortress 底盘运动学，不发布机器人几何模型。
