# 资料和模型署名

37 号是为这次篮球实验设计的虚构成年运动员。发型、发带、球衣、球裤、护具、鞋和表演独立设计。没有将真实球员的照片、面部扫描、录像或动捕数据写入角色。

- 人体基础网格、体型变形、关节和权重采用 [MakeHuman Community / MPFB2 的核心数据](https://github.com/makehumancommunity/mpfb2/tree/232321450cb8f1090efb30dd70465c6749dc94d6/src/mpfb/data)，版本和逐文件哈希见 [输入记录](reference/character-inputs.json)。这些核心数据按 [CC0](https://www.makehumancommunity.org/mpfb/faq/build_other_chargen.html) 提供。软件源代码与核心造型数据的许可不同。
- G1 基于 [Unitree 的 29 轴模型](https://github.com/unitreerobotics/unitree_ros/tree/42af0795621533717003885bdcbe1c88266a1ce4/robots/g1_description)，采用 [BSD 三条款](notices/g1/LICENSE)。复用了连杆轮廓和坐标系。传感器盖、面罩内衬、转接件、鞋底等经过补模。
- W02 基于 [Sharpa Wave 模型](https://github.com/sharpa-robotics/sharpa-tacmap/tree/f00ff10e7270190c7445b42e844b089afac23749/assets/sharpawave)。由右手模型转换为成对的左右手，调整装配、表面和碰撞几何。详见 [Apache 2.0 许可](notices/w02/LICENSE)和[声明](notices/w02/NOTICE)。
- [建模尺寸](reference/dimensions.md)记录了球、篮架、场地和设施的参考型号。外形与材质按公开资料拟合，不代表厂商认证。
- 运动回放的网页使用 Three.js。离线动作包包含其 MIT 许可，生成的网页保留原作者声明。

## 规则和动作参考

[第 4 条第 III 节](https://official.nba.com/rule-no-4-definitions/)定义收球。[第 10 条第 XIII 节](https://official.nba.com/rule-no-10-violations-and-penalties/)说明行进间收球后允许的脚步。[官方走步判例](https://videorulebook.nba.com/archive/travel-on-drive-too-many-steps-after-gather-3/)可用于对照。

技术参考包括 [NBA 的突破、假动作与上篮](https://www.nba.com/watch/video/lebron-james-drives-pump-fakes-and-scores-the-layup)、[行进变向与跳投](https://www.nba.com/watch/video/allen-iverson-crossover-and-pull-up-jumper-vs-bulls-in-1997)、[胯下运球](https://www.nba.com/watch/video/2017/10/11/0011700060-bos-cha-play-3)和 [Jr. NBA 的脚步练习](https://jr.nba.com/basketball-practice-plans/mvp/page/7/)。链接用于研究动作节奏。第二回合的走步是本次设计的假想情节，与参考片中的球员无关。



## 球员形态与衣料观察

用 [NBA 上篮短片](https://giphy.com/gifs/nba-lebron-james-nba-finals-layup-3oEdv9kR4Jsl05gS4w) 观察收球、抬膝和伸臂时的体态，用 [NBA 场边片段](https://giphy.com/gifs/nba-basketball-lebron-james-lakers-hxOxbYeKHHppG6CBTg) 观察肩带贴合和腰侧褶皱，另查阅 [Nike 球衣结构说明](https://www.nike.com/t/michigan-state-replica-mensbasketball-jersey-dxEo2nq9/NCBJ0GEUMST-VHA)。资料只用于观察通用姿态、衣料和灯光。球员为原创人物，未复制真实球员的身份、动作或队服。第二回合的四步上篮是虚构的规则演示。参考片段不包含在压缩包中。
