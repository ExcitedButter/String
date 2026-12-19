# 器材与建模尺寸

这里只列出共用的器材。新版球员的骨架与造型见根目录说明。

| 部件 | 设计依据和采用值 | 使用范围 |
| --- | --- | --- |
| 机器人 | [Unitree G1 EDU](https://www.unitree.com/g1/) 的 [29 轴模型](https://github.com/unitreerobotics/unitree_ros/tree/42af0795621533717003885bdcbe1c88266a1ce4/robots/g1_description) | 原始连杆坐标和外壳。面罩、传感器盖和光带按[产品参考图](https://www.unitree.com/images/773f6a21c6764bc8bfd9da5f9d714ecf_3840x3600.jpg)补模，内部构造为外观近似。 |
| 左右手 | [Sharpa W02](https://www.sharpa.com/pages/w02) 与 [Sharpa 原始模型](https://github.com/sharpa-robotics/sharpa-tacmap/tree/f00ff10e7270190c7445b42e844b089afac23749/assets/sharpawave)，每手 21 轴 | 以右手 USD 为基准，成对装配。独立的手指关节和皮垫接触。 |
| 腕部转接件与鞋底 | A、B 两版装配剖面、鞋底和 BOM（原动作包的 O01-geometry.pdf 第 2 页） | 选用 B 版，外径 43 mm、内孔 20 mm、厚 9.4 mm，单件约 27.962 g。每足用 4 个半径 8 mm 的球形接触体。定制概念件，尚未实物测量。 |
| 篮球 | [Molten BG5000](https://sports.molten.co.jp/en/basketball/bg5000/index.html) 7 号球的 12 片结构。模型直径 240 mm、质量 600 g、三轴转动惯量均为 0.0054756 kg·m² | 球心与转动来自仿真。皮面压痕作外观近似，沟槽、气门和印字随外皮转动。 |
| 场地和木地板 | [FIBA 场地图](https://assets.fiba.basketball/image/upload/documents-corporate-fiba-official-rules-2024-v10a.pdf#page=7) 与 [Junckers Arena Master D 13.1](https://www.junckers.com/wood-flooring/guidance/technical-advice/product-data-sheets/d-floor-systems-sport/arena-master-specifiers-and-installation-instructions-d-13-1) | 28 × 15 m 比赛区、50 mm 线宽。枫木板块逐件铺设，木纹和表面反光为渲染材质。 |
| 移动篮架 | [Schelde Sports Super SAM 325 PRO](https://www.scheldesports.com/super-sam-325-pro-portable-basketball-backstop)，投影 3.25 m，篮板 1.80 × 1.05 m | 近端篮圈上沿 3.050 m、内径 450 mm。36 段活动网绳提供约束，24 条可见编织绳由节点位置重建。支臂、护垫和连接件按外形建模。 |
| 墙面防护 | [Bison WP62UF](https://bisoninc.us/protector-solid-color-flange-mount-wall-padding-2%E2%80%B2-x-6%E2%80%B2-panel/) | 609.6 × 1828.8 mm 分格、50.8 mm 泡棉。建筑布置为原创训练馆。 |
| 高棚灯 | [Philips GentleSpace Gen3 BY480P](https://www.assets.signify.com/is/content/Signify/910500465539_EU.en_BG.PROF.FP#page=2) | 460 × 410 × 104 mm 外廓，8 × 5 阵列。灯壳、吊点和照明强度为近似。 |
| 两侧墙钟 | [Bodet 6002 C](https://static.bodet-sport.com/images/stories/EN/pdfs/652631_Documentation_commerciale_Sport_WEB_EN.pdf#page=17) 与 [BT6002 C 尺寸表](https://www.ruse-sport.com/wp-content/uploads/642b21-data_sheet-bt6002c.pdf#page=2) | 外廓 410 × 305 × 113.5 mm。自制七段点阵随回合计时，从 24 开始，整套训练时钟第 9 秒回到 24。支架与点间距为估计值。 |
