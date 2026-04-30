# 5.1 语义引导的区域约束探索策略

## 5.1.1 问题定义与动机

在室内无人机目标物体导航任务中，全局探索策略虽能保证空间覆盖的完备性，但存在探索效率低下的问题。当目标物体位于特定语义区域（如"冰箱位于厨房"）时，无差别的全局探索将导致大量计算资源浪费在无关区域。本节研究如何利用语义先验知识，将探索空间约束至目标物体的高概率存在区域，从而提高探索效率。

形式化地，定义探索问题为：给定初始位姿 $\mathbf{p}*0 \in \mathbb{SE}(3)$、目标物体类别 $c*{\text{target}}$ 及其关联语义区域 $\mathcal{R}_{\text{sem}}$，规划探索轨迹序列 ${\boldsymbol{\tau}*i}*{i=1}^N$，使得：

$$ \min_{{\boldsymbol{\tau}*i}} \sum*{i=1}^N \left( \mathcal{L}_{\text{path}}(\boldsymbol{\tau}_i) + \lambda_t T_i \right) $$

$$ \text{s.t.} \quad \mathcal{V}*{\text{explored}} \supseteq \mathcal{V}*{\text{target}}, \quad \boldsymbol{\tau}*i \in \mathcal{C}*{\text{free}} $$

其中 $\mathcal{L}*{\text{path}}$ 为路径长度泛函，$T_i$ 为执行时间，$\mathcal{V}*{\text{explored}}$ 为已探索体素集合，$\mathcal{V}*{\text{target}}$ 为目标物体占据的体素集合，$\mathcal{C}*{\text{free}}$ 为无碰撞配置空间。

传统前沿点探索方法的核心问题在于：前沿点 $\mathbf{f} \in \mathcal{F}$ 的生成仅依赖局部占据信息，缺乏对目标物体空间分布的语义约束，导致探索过程在全局范围内均匀扩散。

## 5.1.2 基于区域包围盒的前沿点约束生成

### 5.1.2.1 语义区域的几何表示

语义区域 $\mathcal{R}*{\text{sem}}$ 通过轴对齐包围盒（Axis-Aligned Bounding Box, AABB）进行几何化表示。给定二维占据栅格地图 $\mathcal{M} \in {0,1}^{W \times H}$，通过区域分割算法得到语义标签图 $\mathcal{S} \in \mathbb{N}^{W \times H}$，其中每个像素 $(u,v)$ 对应区域标识 $s*{uv}$。

对于目标语义区域 $\mathcal{R}_k$（$k$ 为区域ID），其包围盒定义为：

$$ \mathcal{B}*k = \left{ \mathbf{p} \in \mathbb{R}^3 \mid \mathbf{b}*{\min}^k \leq \mathbf{p} \leq \mathbf{b}_{\max}^k \right} $$

其中边界点通过像素坐标到世界坐标的映射计算：

$$ \mathbf{b}*{\min}^k = \begin{bmatrix} x*{\min} \ y_{\min} \ z_{\text{ground}} \end{bmatrix}, \quad \mathbf{b}*{\max}^k = \begin{bmatrix} x*{\max} \ y_{\max} \ z_{\text{ceiling}} \end{bmatrix} $$

$$ x_{\min} = r \cdot u_{\min} + o_x, \quad y_{\min} = r \cdot (H - v_{\max}) + o_y $$

式中 $r$ 为地图分辨率（米/像素），$(o_x, o_y)$ 为地图原点在世界坐标系中的位置，$(u_{\min}, v_{\min}, u_{\max}, v_{\max})$ 为区域 $\mathcal{R}*k$ 在图像坐标系中的边界，$z*{\text{ground}}$ 和 $z_{\text{ceiling}}$ 分别为地面和天花板高度。

### 5.1.2.2 约束前沿点搜索的数学建模

前沿点定义为已知自由空间与未知空间的边界体素。传统方法在全局范围 $\mathcal{W} = [x_{\min}^{\text{map}}, x_{\max}^{\text{map}}] \times [y_{\min}^{\text{map}}, y_{\max}^{\text{map}}] \times [z_{\min}^{\text{map}}, z_{\max}^{\text{map}}]$ 内搜索满足条件的体素：

$$ \mathcal{F}_{\text{global}} = \left{ \mathbf{v} \in \mathcal{W} \mid m(\mathbf{v}) = \text{FREE} \land \exists \mathbf{v}' \in \mathcal{N}(\mathbf{v}), m(\mathbf{v}') = \text{UNKNOWN} \right} $$

其中 $m(\mathbf{v})$ 为体素 $\mathbf{v}$ 的占据状态，$\mathcal{N}(\mathbf{v})$ 为六连通邻域。

引入语义区域约束后，搜索空间被限制为包围盒内部：

$$ \mathcal{F}_{\text{constrained}} = \left{ \mathbf{v} \in \mathcal{B}_k \mid m(\mathbf{v}) = \text{FREE} \land \exists \mathbf{v}' \in \mathcal{N}(\mathbf{v}), m(\mathbf{v}') = \text{UNKNOWN} \right} $$

为避免边界效应，引入安全边距 $\delta_{\text{margin}}$，定义收缩包围盒：

$$ \mathcal{B}*k^{\text{safe}} = \left{ \mathbf{p} \in \mathbb{R}^3 \mid \mathbf{b}*{\min}^k + \delta_{\text{margin}} \mathbf{1} \leq \mathbf{p} \leq \mathbf{b}*{\max}^k - \delta*{\text{margin}} \mathbf{1} \right} $$

最终的约束前沿点集合为：

$$ \mathcal{F}*{\text{sem}} = \mathcal{F}*{\text{constrained}} \cap \mathcal{B}_k^{\text{safe}} $$

### 5.1.2.3 前沿点聚类与视点采样

为减少轨迹规划的组合复杂度，对前沿点进行空间聚类。采用区域生长算法，将空间邻近的前沿点合并为簇 $\mathcal{C}*j \subset \mathcal{F}*{\text{sem}}$：

$$ \mathcal{C}*j = \left{ \mathbf{v} \in \mathcal{F}*{\text{sem}} \mid |\mathbf{v} - \mathbf{c}*j| \leq d*{\text{cluster}} \right} $$

其中 $\mathbf{c}*j$ 为簇中心，$d*{\text{cluster}}$ 为聚类半径。簇中心通过质心计算：

$$ \mathbf{c}_j = \frac{1}{|\mathcal{C}*j|} \sum*{\mathbf{v} \in \mathcal{C}_j} \mathbf{v} $$

对于每个前沿簇 $\mathcal{C}*j$，在其周围采样候选视点集合 $\mathcal{V}\*j$。视点采样采用圆柱坐标系，在距离簇中心 $r \in [r\*{\min}, r*{\max}]$、方位角 $\phi \in [0, 2\pi)$ 的圆周上均匀采样：

$$ \mathbf{v}_{j,k} = \mathbf{c}*j + \begin{bmatrix} r_k \cos\phi_k \ r_k \sin\phi_k \ 0 \end{bmatrix}, \quad k = 1, \ldots, N*{\text{view}} $$

视点的偏航角指向簇中心：

$$ \psi_{j,k} = \text{atan2}(\mathbf{c}*j^y - \mathbf{v}*{j,k}^y, \mathbf{c}*j^x - \mathbf{v}*{j,k}^x) $$

## 5.1.3 探索与检测并行架构及状态同步机制

### 5.1.3.1 多阶段探索状态机设计

系统采用有限状态机（Finite State Machine, FSM）管理探索流程，定义状态集合 $\mathcal{S} = {\text{STAGE}_1, \text{STAGE}_2, \text{STAGE}_3, \text{STAGE}_4, \text{STAGE}_5}$，状态转移函数 $\delta: \mathcal{S} \times \mathcal{E} \rightarrow \mathcal{S}$，其中 $\mathcal{E}$ 为事件集合。

各阶段定义如下：

- **STAGE 1（全局探索）**：在全局范围 $\mathcal{W}$ 内执行前沿点探索，构建完整环境地图 $\mathcal{M}_{\text{global}}$。
- **STAGE 2（区域导航）**：接收语义定位器输出的目标区域包围盒 $\mathcal{B}_k$，规划轨迹导航至包围盒中心 $\mathbf{c}_k$。
- **STAGE 3（约束探索）**：在包围盒 $\mathcal{B}_k$ 内执行约束前沿点探索，同时激活目标检测模块。
- **STAGE 4（精确定位）**：导航至检测到的目标物体最优观测位姿 $\mathbf{p}_{\text{opt}}$。
- **STAGE 5（任务完成）**：返回初始位置或执行后续任务。

状态转移条件形式化为：

$$ \delta(\text{STAGE}*1, e*{\text{map_complete}}) = \text{STAGE}_2 $$

$$ \delta(\text{STAGE}*2, e*{\text{reach_bbox}}) = \text{STAGE}_3 $$

$$ \delta(\text{STAGE}*3, e*{\text{object_detected}}) = \text{STAGE}_4 $$

其中 $e_{\text{map_complete}}$ 表示全局地图构建完成，$e_{\text{reach_bbox}}$ 表示到达目标区域，$e_{\text{object_detected}}$ 表示目标物体检测成功。

### 5.1.3.2 探索-检测异步通信机制

探索模块与检测模块通过ROS服务接口实现异步通信。定义服务请求-响应对 $(q, a)$，其中 $q$ 为探索模块发起的决策请求，$a$ 为检测模块返回的决策结果。

通信协议定义为：

$$ a = \begin{cases} \text{CONTINUE} & \text{if } \mathcal{D}*{\text{det}} = \emptyset \land t < t*{\max} \ \text{SUCCESS}(\mathbf{p}*{\text{opt}}, \psi*{\text{opt}}) & \text{if } \exists d \in \mathcal{D}*{\text{det}}, \text{conf}(d) > \theta*{\text{conf}} \ \text{FAILURE} & \text{if } t \geq t_{\max} \land \mathcal{D}_{\text{det}} = \emptyset \end{cases} $$

其中 $\mathcal{D}*{\text{det}}$ 为检测结果集合，$t$ 为当前探索时间，$t*{\max}$ 为超时阈值，$\text{conf}(d)$ 为检测置信度，$\theta_{\text{conf}}$ 为置信度阈值，$(\mathbf{p}*{\text{opt}}, \psi*{\text{opt}})$ 为最优观测位姿。

状态同步通过共享变量 $s_{\text{stage}} \in \mathbb{N}$ 实现，探索模块发布当前阶段：

$$ \text{publish}(\text{/UAV_stage}, s_{\text{stage}}) $$

检测模块订阅该话题，根据阶段状态调整检测策略：

$$ \text{strategy}*{\text{det}} = \begin{cases} \text{IDLE} & \text{if } s*{\text{stage}} \in {1, 2} \ \text{ACTIVE} & \text{if } s_{\text{stage}} = 3 \ \text{VERIFY} & \text{if } s_{\text{stage}} = 4 \end{cases} $$

## 5.1.4 基于检测状态的探索终止条件设计

探索终止条件设计为多准则逻辑组合，定义终止谓词 $\Phi_{\text{term}}: \mathcal{S}*{\text{expl}} \times \mathcal{S}*{\text{det}} \rightarrow {\text{true}, \text{false}}$，其中 $\mathcal{S}*{\text{expl}}$ 为探索状态空间，$\mathcal{S}*{\text{det}}$ 为检测状态空间。

终止条件形式化为：

$$ \Phi_{\text{term}} = \Phi_{\text{frontier}} \lor \Phi_{\text{detection}} \lor \Phi_{\text{timeout}} $$

各子条件定义如下：

**前沿点耗尽准则**：

$$ \Phi_{\text{frontier}} = \left( |\mathcal{F}_{\text{sem}}| = 0 \right) \land \left( \forall \mathcal{C}_j, \text{visited}(\mathcal{C}_j) = \text{true} \right) $$

**检测成功准则**：

$$ \Phi_{\text{detection}} = \exists d \in \mathcal{D}*{\text{det}}, \left( \text{conf}(d) > \theta*{\text{conf}} \right) \land \left( \text{IoU}(d, d_{\text{prev}}) > \theta_{\text{IoU}} \right) $$

其中 $\text{IoU}(d, d_{\text{prev}})$ 为当前检测框与历史检测框的交并比，用于验证检测稳定性。

**超时保护准则**：

$$ \Phi_{\text{timeout}} = \left( t - t_{\text{start}} > T_{\text{max}} \right) \lor \left( L_{\text{path}} > L_{\text{max}} \right) $$

其中 $t_{\text{start}}$ 为阶段开始时间，$T_{\text{max}}$ 为最大探索时长，$L_{\text{path}}$ 为累计路径长度，$L_{\text{max}}$ 为路径长度上限。

我将结合项目代码继续撰写5.2节内容。首先让我深入分析obj_det模块的实现细节。

现在我将撰写5.2节内容：

# 5.2 基于开放词汇模型的目标检测与空间定位

## 5.2.1 问题定义与挑战

在室内无人机目标物体导航任务中，传统的闭集目标检测方法（如YOLO、Faster R-CNN）受限于预定义类别集合，无法泛化至训练集外的物体类别。当用户指定任意目标物体（如"冰箱"、"沙发"）时，系统需具备开放词汇（Open-Vocabulary）检测能力。同时，二维图像检测结果需映射至三维空间，以支持无人机的空间导航。

形式化地，定义目标检测与定位问题为：给定RGB-D图像对 $(\mathbf{I}*{\text{rgb}}, \mathbf{I}*{\text{depth}})$、相机位姿 $\mathbf{T}_{\text{cam}} \in \mathbb{SE}(3)$ 及目标类别文本描述 $\mathbf{q}*{\text{text}}$，输出目标物体在世界坐标系下的三维位置 $\mathbf{p}_{\text{obj}} \in \mathbb{R}^3$ 及其置信度 $c \in [0,1]$：

$$ (\mathbf{p}*{\text{obj}}, c) = \mathcal{F}*{\text{detect}}(\mathbf{I}*{\text{rgb}}, \mathbf{I}*{\text{depth}}, \mathbf{T}_{\text{cam}}, \mathbf{q}*{\text{text}}) $$

该问题面临三个核心挑战：

1. **开放词汇检测**：如何在未见过的类别上实现高精度检测？
2. **深度噪声鲁棒性**：如何处理深度图中的缺失值、离群点和测量噪声？
3. **多观测融合**：如何关联不同视角下的同一物体实例并融合其位置估计？

## 5.2.2 基于GroundingDINO的视觉-语言联合检测

### 5.2.2.1 视觉-语言特征对齐机制

GroundingDINO采用Transformer架构实现图像特征与文本特征的跨模态对齐。给定输入图像 $\mathbf{I} \in \mathbb{R}^{H \times W \times 3}$ 和文本查询 $\mathbf{q}_{\text{text}}$，模型首先提取视觉特征和文本特征：

**视觉特征提取**：采用骨干网络（如Swin Transformer）提取多尺度特征图：

$$ \mathbf{F}_{\text{vis}} = {\mathbf{F}*l}*{l=1}^L, \quad \mathbf{F}_l \in \mathbb{R}^{H_l \times W_l \times D} $$

其中 $L$ 为特征金字塔层数，$D$ 为特征维度。特征图被展平为序列：

$$ \mathbf{f}*{\text{vis}} = \text{Flatten}(\mathbf{F}*{\text{vis}}) \in \mathbb{R}^{N_{\text{vis}} \times D} $$

**文本特征提取**：使用预训练语言模型（如BERT）编码文本查询：

$$ \mathbf{f}*{\text{text}} = \text{BERT}(\mathbf{q}*{\text{text}}) \in \mathbb{R}^{N_{\text{text}} \times D} $$

### 5.2.2.2 跨模态注意力与边界框回归

GroundingDINO通过跨模态注意力机制融合视觉和文本特征。定义查询嵌入 $\mathbf{Q} \in \mathbb{R}^{N_q \times D}$（$N_q$ 为查询数量），通过多头注意力计算与视觉特征和文本特征的相关性：

**视觉-查询注意力**：

$$ \mathbf{A}*{\text{vis}} = \text{Softmax}\left(\frac{\mathbf{Q} \mathbf{f}*{\text{vis}}^T}{\sqrt{D}}\right) \in \mathbb{R}^{N_q \times N_{\text{vis}}} $$

**文本-查询注意力**：

$$ \mathbf{A}*{\text{text}} = \text{Softmax}\left(\frac{\mathbf{Q} \mathbf{f}*{\text{text}}^T}{\sqrt{D}}\right) \in \mathbb{R}^{N_q \times N_{\text{text}}} $$

融合特征通过加权求和获得：

$$ \mathbf{f}*{\text{fused}} = \mathbf{A}*{\text{vis}} \mathbf{f}*{\text{vis}} + \lambda*{\text{text}} \mathbf{A}*{\text{text}} \mathbf{f}*{\text{text}} $$

其中 $\lambda_{\text{text}}$ 为文本特征权重。

边界框预测通过多层感知机（MLP）实现：

$$ \mathbf{b}*i = \text{MLP}*{\text{box}}(\mathbf{f}*{\text{fused}}^{(i)}) = [u*{\min}, v_{\min}, u_{\max}, v_{\max}]^T $$

置信度预测通过分类头计算：

$$ c_i = \sigma\left(\text{MLP}*{\text{cls}}(\mathbf{f}*{\text{fused}}^{(i)})\right) $$

其中 $\sigma(\cdot)$ 为Sigmoid激活函数。

### 5.2.2.3 检测后处理与异常过滤

为提高检测鲁棒性，引入多准则过滤机制。定义有效检测集合：

$$ \mathcal{B}*{\text{valid}} = \left{ \mathbf{b}\*i \mid c_i > \theta\*{\text{conf}} \land \mathcal{P}*{\text{area}}(\mathbf{b}*i) \land \mathcal{P}*{\text{aspect}}(\mathbf{b}_i) \right} $$

**面积比约束**：排除覆盖整幅图像的异常检测框

$$ \mathcal{P}*{\text{area}}(\mathbf{b}) = \left( \frac{(u*{\max} - u_{\min})(v_{\max} - v_{\min})}{HW} < \rho_{\text{max}} \right) $$

其中 $\rho_{\text{max}}$ 为最大面积比阈值（通常取0.95）。

**宽高比约束**：排除宽度或高度接近图像尺寸的检测框

$$ \mathcal{P}*{\text{aspect}}(\mathbf{b}) = \left( \frac{u*{\max} - u_{\min}}{W} < 0.98 \right) \land \left( \frac{v_{\max} - v_{\min}}{H} < 0.98 \right) $$

最终选择置信度最高的检测框：

$$ \mathbf{b}^* = \arg\max_{\mathbf{b} \in \mathcal{B}_{\text{valid}}} c(\mathbf{b}) $$

## 5.2.3 深度图反投影与DBSCAN聚类的三维定位

### 5.2.3.1 基于深度有效性的掩码生成

给定检测边界框 $\mathbf{b}^* = [u_{\min}, v_{\min}, u_{\max}, v_{\max}]^T$ 和深度图 $\mathbf{I}_{\text{depth}} \in \mathbb{R}^{H \times W}$，首先生成二值掩码 $\mathbf{M} \in {0,1}^{H \times W}$：

$$ \mathbf{M}(u,v) = \begin{cases} 1 & \text{if } (u,v) \in \mathcal{R}*{\text{box}} \land d*{\min} \leq \mathbf{I}*{\text{depth}}(u,v) \leq d*{\max} \ 0 & \text{otherwise} \end{cases} $$

其中 $\mathcal{R}*{\text{box}} = [u*{\min}, u_{\max}] \times [v_{\min}, v_{\max}]$ 为边界框区域，$d_{\min}$ 和 $d_{\max}$ 为深度有效范围。深度值需通过缩放因子 $s_{\text{depth}}$ 转换为米制单位：

$$ d(u,v) = \frac{\mathbf{I}*{\text{depth}}(u,v)}{s*{\text{depth}}} $$

### 5.2.3.2 针孔相机模型的反投影变换

对于掩码内的每个像素 $(u,v)$，通过针孔相机模型反投影至相机坐标系。定义相机内参矩阵：

$$ \mathbf{K} = \begin{bmatrix} f_x & 0 & c_x \ 0 & f_y & c_y \ 0 & 0 & 1 \end{bmatrix} $$

其中 $(f_x, f_y)$ 为焦距，$(c_x, c_y)$ 为主点坐标。反投影公式为：

$$ \mathbf{p}^{\text{cam}}(u,v) = d(u,v) \cdot \mathbf{K}^{-1} \begin{bmatrix} u \ v \ 1 \end{bmatrix} = \begin{bmatrix} \frac{(u - c_x) d(u,v)}{f_x} \ \frac{(v - c_y) d(u,v)}{f_y} \ d(u,v) \end{bmatrix} $$

所有有效像素的反投影点构成相机坐标系下的点云：

$$ \mathcal{P}^{\text{cam}} = \left{ \mathbf{p}^{\text{cam}}(u,v) \mid \mathbf{M}(u,v) = 1 \right} $$

### 5.2.3.3 DBSCAN聚类的离群点滤除

深度图噪声和边界效应会引入离群点。采用DBSCAN（Density-Based Spatial Clustering of Applications with Noise）算法进行聚类滤波。

**DBSCAN算法定义**：给定点云 $\mathcal{P}^{\text{cam}}$、邻域半径 $\epsilon$ 和最小点数 $N*{\min}$，定义核心点集合：

$$ \mathcal{C}*{\text{core}} = \left{ \mathbf{p} \in \mathcal{P}^{\text{cam}} \mid |\mathcal{N}*\epsilon(\mathbf{p})| \geq N*{\min} \right} $$

其中 $\mathcal{N}*\epsilon(\mathbf{p}) = {\mathbf{p}' \in \mathcal{P}^{\text{cam}} \mid |\mathbf{p}' - \mathbf{p}| \leq \epsilon}$ 为 $\epsilon$-邻域。根据实际系统参数设置，取 $\epsilon = 0.02\text{m}$，$N*{\min} = 10$。

点 $\mathbf{p}_i$ 和 $\mathbf{p}_j$ 属于同一簇当且仅当存在核心点序列 ${\mathbf{p}*k}*{k=1}^K$ 使得：

$$ \mathbf{p}*i \in \mathcal{N}*\epsilon(\mathbf{p}*1), \quad \mathbf{p}\*j \in \mathcal{N}\*\epsilon(\mathbf{p}\*K), \quad \mathbf{p}\*{k+1} \in \mathcal{N}*\epsilon(\mathbf{p}_k), \quad \forall k $$

**最大簇选择**：选择包含点数最多的簇作为目标物体点云：

$$ \mathcal{P}*{\text{refined}} = \arg\max*{\mathcal{C}_j \in {\mathcal{C}_1, \ldots, \mathcal{C}_K}} |\mathcal{C}_j| $$

### 5.2.3.4 坐标系变换与三维包围盒估计

将精炼点云从相机坐标系变换至世界坐标系。定义相机位姿变换矩阵 $\mathbf{T}_{\text{cam}} \in \mathbb{SE}(3)$：

$$ \mathbf{T}_{\text{cam}} = \begin{bmatrix} \mathbf{R}_{\text{cam}} & \mathbf{t}_{\text{cam}} \ \mathbf{0}^T & 1 \end{bmatrix} $$

其中 $\mathbf{R}_{\text{cam}} \in \text{SO}(3)$ 为旋转矩阵，$\mathbf{t}_{\text{cam}} \in \mathbb{R}^3$ 为平移向量。考虑机体到相机的外参变换 $\mathbf{T}_{\text{body}}^{\text{cam}}$，完整变换为：

$$ \mathbf{p}*{\text{world}} = \mathbf{T}_{\text{cam}} \cdot \mathbf{T}*{\text{body}}^{\text{cam}} \cdot \begin{bmatrix} \mathbf{p}^{\text{cam}} \ 1 \end{bmatrix} $$

世界坐标系点云为：

$$ \mathcal{P}*{\text{world}} = \left{ \mathbf{p}*{\text{world}}^{(i)} \mid \mathbf{p}^{\text{cam},(i)} \in \mathcal{P}*{\text{refined}} \right} $$

计算轴对齐包围盒（AABB）：

$$ \mathbf{b}*{\text{3D}} = [\mathbf{p}*{\min}, \mathbf{p}*{\max}], \quad \mathbf{p}*{\min} = \min_{\mathbf{p} \in \mathcal{P}*{\text{world}}} \mathbf{p}, \quad \mathbf{p}*{\max} = \max_{\mathbf{p} \in \mathcal{P}_{\text{world}}} \mathbf{p} $$

目标物体中心位置为包围盒中心：

$$ \mathbf{p}*{\text{obj}} = \frac{\mathbf{p}*{\min} + \mathbf{p}_{\max}}{2} $$

## 5.2.4 基于EMA的实例关联与多观测融合

### 5.2.4.1 多模态相似度度量

为关联不同时刻的观测，定义观测对 $(\mathcal{O}_i, \mathcal{O}_j)$ 之间的相似度。每个观测包含空间信息（点云 $\mathcal{P}_i$、3D包围盒 $\mathbf{b}_i$）和语义信息（CLIP视觉特征 $\mathbf{f}_i^{\text{vis}}$）。

**空间相似度**：基于点云重叠率计算。使用FAISS库构建KD树索引，计算邻域内点的比例：

$$ s_{\text{spatial}}(\mathcal{O}_i, \mathcal{O}_j) = \max\left( \frac{|{\mathbf{p} \in \mathcal{P}_i \mid d(\mathbf{p}, \mathcal{P}_j) < r}|}{|\mathcal{P}_i|}, \frac{|{\mathbf{p} \in \mathcal{P}_j \mid d(\mathbf{p}, \mathcal{P}_i) < r}|}{|\mathcal{P}_j|} \right) $$

其中 $d(\mathbf{p}, \mathcal{P})$ 为点 $\mathbf{p}$ 到点云 $\mathcal{P}$ 的最近邻距离（通过FAISS的IndexFlatL2计算），$r$ 为邻域半径（实验中设为0.02m）。

**视觉相似度**：基于CLIP特征的余弦相似度：

$$ s_{\text{visual}}(\mathcal{O}_i, \mathcal{O}_j) = \frac{\mathbf{f}_i^{\text{vis}} \cdot \mathbf{f}_j^{\text{vis}}}{|\mathbf{f}_i^{\text{vis}}| |\mathbf{f}_j^{\text{vis}}|} $$

**综合相似度**：当前实现采用等权重融合空间和视觉相似度：

$$ s(\mathcal{O}_i, \mathcal{O}*j) = s*{\text{spatial}}(\mathcal{O}_i, \mathcal{O}*j) + s*{\text{visual}}(\mathcal{O}_i, \mathcal{O}_j) $$

### 5.2.4.2 基于相似度矩阵的数据关联

给定当前帧观测集合 ${\mathcal{O}*i^{\text{curr}}}*{i=1}^{N_{\text{curr}}}$ 和历史地图中的物体实例 ${\mathcal{M}*j}*{j=1}^{N_{\text{map}}}$，构建相似度矩阵：

$$ \mathbf{S} \in \mathbb{R}^{N_{\text{curr}} \times N_{\text{map}}}, \quad \mathbf{S}_{ij} = s(\mathcal{O}_i^{\text{curr}}, \mathcal{M}_j) $$

对于每个当前观测 $\mathcal{O}_i^{\text{curr}}$，通过最大相似度匹配：

$$ j^* = \arg\max_{j} \mathbf{S}_{ij} $$

匹配成功条件为：

$$ \text{matched}(i) = \begin{cases} j^* & \text{if } \mathbf{S}*{ij^\*} > \theta*{\text{sim}} \ \text{NEW} & \text{otherwise} \end{cases} $$

其中 $\theta_{\text{sim}}$ 为相似度阈值。若无匹配，则创建新实例。

### 5.2.4.3 指数移动平均的位置融合

对于匹配成功的观测，采用指数移动平均（Exponential Moving Average, EMA）更新物体位置估计。定义实例 $\mathcal{M}_j$ 的位置状态为 $\mathbf{p}_j^{(t)}$，在时刻 $t$ 接收到新观测 $\mathcal{O}_i$ 的位置 $\mathbf{p}_i^{\text{obs}}$ 后，更新规则为：

$$ \mathbf{p}_j^{(t+1)} = \alpha \cdot \mathbf{p}_i^{\text{obs}} + (1 - \alpha) \cdot \mathbf{p}_j^{(t)} $$

其中 $\alpha \in (0,1)$ 为平滑系数（实验中设为0.3）。该更新等价于对历史观测的指数加权：

$$ \mathbf{p}*j^{(t+1)} = \sum*{k=0}^{t} \alpha (1-\alpha)^k \mathbf{p}_{t-k}^{\text{obs}} $$

置信度更新采用类似机制：

$$ c_j^{(t+1)} = \alpha \cdot c_i^{\text{obs}} + (1 - \alpha) \cdot c_j^{(t)} $$

**观测计数更新**：记录实例被观测的次数 $n_j$：

$$ n_j^{(t+1)} = n_j^{(t)} + 1 $$

当 $n_j \geq N_{\text{min}}$ 时，实例被标记为有效（VALID）。*注：当前实现中 $n_j$ 仅用于稳定性判据（观测次数阈值），位置与置信度融合仍采用固定 $\alpha$ 的EMA更新，并未引入按观测次数加权的更新项。*

我将结合项目代码继续撰写5.3节内容。首先让我分析相关的导航控制和闭环机制实现。

现在我将撰写5.3节内容：

# 5.3 目标确认与导航闭环控制机制

## 5.3.1 问题定义与闭环控制需求

在完成区域约束探索和目标检测后，系统需验证检测结果的可靠性并导航至最优观测位姿以实现精确定位。传统的开环检测方法缺乏对检测结果的二次确认，易受单次观测噪声影响。本节研究两阶段检测-导航-再检测闭环控制机制，通过多次观测融合提高目标定位的鲁棒性。

形式化地，定义闭环控制问题为：给定初次检测结果集合 ${\mathcal{D}*i}*{i=1}^{N_{\text{det}}}$、当前无人机位姿 $\mathbf{p}*{\text{uav}} \in \mathbb{SE}(3)$ 及目标物体估计位置 $\hat{\mathbf{p}}*{\text{obj}}$，规划导航轨迹 $\boldsymbol{\tau}*{\text{nav}}$ 至最优观测位姿 $\mathbf{p}*{\text{opt}}$，并执行二次检测验证：

$$ \mathcal{V}*{\text{result}} = \mathcal{F}*{\text{loop}}({\mathcal{D}*i}, \mathbf{p}*{\text{uav}}, \hat{\mathbf{p}}_{\text{obj}}) $$

其中验证结果 $\mathcal{V}_{\text{result}} \in {\text{SUCCESS}, \text{CONTINUE}, \text{FAILURE}}$ 决定后续行为。

该问题面临三个核心挑战：

1. **最优观测位姿计算**：如何从历史观测中提取最佳观测几何配置？
2. **精确位姿控制**：如何实现厘米级位置精度和度级角度精度？
3. **失败回退策略**：如何在二次检测失败时恢复探索并避免陷入局部最优？

## 5.3.2 两阶段检测-导航-再检测闭环流程

### 5.3.2.1 闭环状态机建模

定义闭环控制状态机 $\mathcal{M}*{\text{loop}} = (\mathcal{S}*{\text{loop}}, \mathcal{E}*{\text{loop}}, \delta*{\text{loop}}, s_0)$，其中状态集合为：

$$ \mathcal{S}_{\text{loop}} = {\text{EXPLORE}, \text{DETECT}_1, \text{NAVIGATE}, \text{DETECT}_2, \text{SUCCESS}, \text{FAILURE}} $$

状态转移函数 $\delta_{\text{loop}}: \mathcal{S}*{\text{loop}} \times \mathcal{E}*{\text{loop}} \rightarrow \mathcal{S}_{\text{loop}}$ 定义如下：

**阶段1：初次检测（DETECT_1）**

在区域约束探索过程中并行执行目标检测。定义检测成功条件：

$$ \Phi_{\text{det1}} = \exists \mathcal{I} \in \mathcal{F}*{\text{fact}}, \left( n*{\mathcal{I}} \geq N_{\text{min}} \land c_{\mathcal{I}} \geq \theta_{\text{conf}} \right) $$

其中 $\mathcal{F}*{\text{fact}}$ 为目标实例查询库（Fact Table），$\mathcal{I}$ 为实例，$n*{\mathcal{I}}$ 为观测次数，$c_{\mathcal{I}}$ 为融合置信度。

状态转移：

$$ \delta_{\text{loop}}(\text{EXPLORE}, e_{\text{det1_success}}) = \text{NAVIGATE} $$

$$ \delta_{\text{loop}}(\text{EXPLORE}, e_{\text{frontier_empty}}) = \text{FAILURE} $$

**阶段2：导航至最优观测位姿（NAVIGATE）**

计算最优观测位姿 $\mathbf{p}_{\text{opt}}$ 并规划导航轨迹。定义到达条件：

$$ \Phi_{\text{reach}} = \left( |\mathbf{p}*{\text{uav}} - \mathbf{p}*{\text{opt}}| < \epsilon_{\text{pos}} \right) \land \left( |\psi_{\text{uav}} - \psi_{\text{opt}}| < \epsilon_{\text{yaw}} \right) $$

其中 $\epsilon_{\text{pos}}$ 为位置容差（通常取0.1m），$\epsilon_{\text{yaw}}$ 为偏航角容差（通常取0.175 rad，约10°）。

状态转移：

$$ \delta_{\text{loop}}(\text{NAVIGATE}, e_{\text{reach}}) = \text{DETECT}_2 $$

$$ \delta_{\text{loop}}(\text{NAVIGATE}, e_{\text{timeout}}) = \text{CONTINUE} $$

**阶段3：二次检测验证（DETECT_2）**

在最优观测位姿悬停并执行二次检测。定义验证成功条件：

$$ \Phi_{\text{det2}} = \exists \mathcal{D}*{\text{new}}, \left( c(\mathcal{D}*{\text{new}}) \geq \theta_{\text{conf}} \land \text{IoU}(\mathcal{D}*{\text{new}}, \mathcal{D}*{\text{ref}}) > \theta_{\text{IoU}} \right) $$

其中 $\mathcal{D}_{\text{ref}}$ 为初次检测的参考结果，$\text{IoU}(\cdot, \cdot)$ 为交并比。

状态转移：

$$ \delta_{\text{loop}}(\text{DETECT}*2, e*{\text{det2_success}}) = \text{SUCCESS} $$

$$ \delta_{\text{loop}}(\text{DETECT}*2, e*{\text{det2_fail}}) = \text{CONTINUE} $$

### 5.3.2.2 服务请求-响应通信协议

探索模块与检测模块通过ROS服务接口实现同步通信。定义服务请求消息：

$$ \text{Request} = {\mathbf{p}*{\text{best}}, \mathbf{p}*{\text{target}}, t_{\text{req}}} $$

其中 $\mathbf{p}*{\text{best}}$ 为最优观测位姿，$\mathbf{p}*{\text{target}}$ 为目标物体位置，$t_{\text{req}}$ 为请求时间戳。

服务响应消息定义为：

$$ \text{Response} = {d_{\text{decision}}, \mathbf{m}_{\text{info}}} $$

决策码 $d_{\text{decision}}$ 的语义为：

$$ d_{\text{decision}} = \begin{cases} 0 & \text{SHUTDOWN：检测完成，终止检测模块} \ 1 & \text{RESTART：重启检测，准备二次验证} \ 2 & \text{CONTINUE：继续探索，检测未成功} \end{cases} $$

**第一轮决策（探索阶段）**：

当探索模块完成区域探索且前沿点耗尽时，向检测模块发起第一次决策请求。检测模块返回：

$$ d_{\text{decision}}^{(1)} = \begin{cases} 1 & \text{if } \Phi_{\text{det1}} = \text{true} \ 2 & \text{otherwise} \end{cases} $$

若 $d_{\text{decision}}^{(1)} = 1$，探索模块提取最优观测位姿并转入导航阶段；若 $d_{\text{decision}}^{(1)} = 2$，继续探索。

**第二轮决策（验证阶段）**：

当无人机到达最优观测位姿并悬停后，向检测模块发起第二次决策请求。检测模块执行二次检测并返回：

$$ d_{\text{decision}}^{(2)} = \begin{cases} 0 & \text{if } \Phi_{\text{det2}} = \text{true} \ 2 & \text{otherwise} \end{cases} $$

若 $d_{\text{decision}}^{(2)} = 0$，任务成功完成；若 $d_{\text{decision}}^{(2)} = 2$，执行失败回退策略。

## 5.3.3 最优观测位姿计算

### 5.3.3.1 基于历史观测的位姿优化

给定目标实例 $\mathcal{I}$ 的观测历史 $\mathcal{H}*{\mathcal{I}} = {(\mathbf{T}\*i^{\text{cam}}, c_i, t_i)}\*{i=1}^{N*{\text{obs}}}$，其中 $\mathbf{T}_i^{\text{cam}} \in \mathbb{SE}(3)$ 为相机位姿，$c_i$ 为置信度，$t_i$ 为时间戳。

最优观测位姿通过评分函数选择：

$$ \mathbf{T}*{\text{opt}} = \arg\max*{\mathbf{T}*i \in \mathcal{H}*{\mathcal{I}}} S(\mathbf{T}_i, \mathcal{I}) $$

评分函数基于检测置信度：

$$ S(\mathbf{T}, \mathcal{I}) = c(\mathbf{T}) $$

### 5.3.3.2 Look-At变换的偏航角计算

为确保相机始终指向目标物体，需重新计算偏航角。给定相机位置 $\mathbf{p}_{\text{cam}}$ 和目标位置 $\hat{\mathbf{p}}*{\text{obj}}$，计算指向向量：

$$ \mathbf{d} = \hat{\mathbf{p}}*{\text{obj}} - \mathbf{p}_{\text{cam}} $$

在水平面投影并计算偏航角：

$$ \psi_{\text{opt}} = \text{atan2}(d_y, d_x) $$

其中 $(d_x, d_y)$ 为指向向量的水平分量。俯仰角和横滚角保持为零（无人机水平飞行约束）：

$$ \theta_{\text{opt}} = 0, \quad \phi_{\text{opt}} = 0 $$

最优观测位姿的四元数表示通过欧拉角转换获得：

$$ \mathbf{q}*{\text{opt}} = \begin{bmatrix} \cos(\psi*{\text{opt}}/2) \cos(\theta_{\text{opt}}/2) \cos(\phi_{\text{opt}}/2) + \sin(\psi_{\text{opt}}/2) \sin(\theta_{\text{opt}}/2) \sin(\phi_{\text{opt}}/2) \ \sin(\psi_{\text{opt}}/2) \cos(\theta_{\text{opt}}/2) \cos(\phi_{\text{opt}}/2) - \cos(\psi_{\text{opt}}/2) \sin(\theta_{\text{opt}}/2) \sin(\phi_{\text{opt}}/2) \ \cos(\psi_{\text{opt}}/2) \sin(\theta_{\text{opt}}/2) \cos(\phi_{\text{opt}}/2) + \sin(\psi_{\text{opt}}/2) \cos(\theta_{\text{opt}}/2) \sin(\phi_{\text{opt}}/2) \ \cos(\psi_{\text{opt}}/2) \cos(\theta_{\text{opt}}/2) \sin(\phi_{\text{opt}}/2) - \sin(\psi_{\text{opt}}/2) \sin(\theta_{\text{opt}}/2) \cos(\phi_{\text{opt}}/2) \end{bmatrix} $$

## 5.3.4 两阶段精确位姿控制

### 5.3.4.1 粗定位-精定位分层控制架构

为实现高精度位姿控制，采用两阶段控制策略：

**阶段1：粗定位（Coarse Positioning）**

使用轨迹规划器生成B样条轨迹，导航至目标位姿附近。定义粗定位完成条件：

$$ \Phi_{\text{coarse}} = |\mathbf{p}*{\text{uav}} - \mathbf{p}*{\text{opt}}| < \epsilon_{\text{coarse}} $$

其中 $\epsilon_{\text{coarse}}$ 为粗定位容差（通常取1.5m）。

**阶段2：精定位（Fine Positioning）**

切换至直接位姿控制模式，通过高频位姿指令实现精确定位。定义精定位完成条件：

$$ \Phi_{\text{fine}} = \left( |\mathbf{p}*{\text{uav}} - \mathbf{p}*{\text{opt}}| < \epsilon_{\text{fine}} \right) \land \left( |\psi_{\text{uav}} - \psi_{\text{opt}}| < \epsilon_{\text{yaw}} \right) $$

其中 $\epsilon_{\text{fine}} = 0.1$ m（厘米级精度），$\epsilon_{\text{yaw}} = 0.175$ rad（约10°）。

### 5.3.4.2 高频位姿指令生成

精定位阶段以频率 $f_{\text{ctrl}}$（通常取50Hz）发布位姿指令。定义位姿误差：

$$ \mathbf{e}*{\text{pos}}(t) = \mathbf{p}*{\text{opt}} - \mathbf{p}_{\text{uav}}(t) $$

$$ e_{\text{yaw}}(t) = \text{wrap}(\psi_{\text{opt}} - \psi_{\text{uav}}(t)) $$

其中 $\text{wrap}(\cdot)$ 将角度归一化至 $[-\pi, \pi]$：

$$ \text{wrap}(\theta) = \text{atan2}(\sin\theta, \cos\theta) $$

位姿指令直接设置为目标位姿（底层控制器负责误差收敛）：

$$ \mathbf{p}*{\text{cmd}}(t) = \mathbf{p}*{\text{opt}}, \quad \psi_{\text{cmd}}(t) = \psi_{\text{opt}} $$

### 5.3.4.3 控制模式切换协议

定义控制模式标志 $m_{\text{ctrl}} \in {\text{TRAJECTORY}, \text{DIRECT_POSE}}$。模式切换通过ROS话题 `/stage4/direct_pose_mode` 发布：

$$ m_{\text{ctrl}} = \begin{cases} \text{DIRECT_POSE} & \text{if } \Phi_{\text{coarse}} = \text{true} \ \text{TRAJECTORY} & \text{otherwise} \end{cases} $$

切换时刻记为 $t_{\text{switch}}$，需满足平滑过渡条件：

$$ |\dot{\mathbf{p}}*{\text{uav}}(t*{\text{switch}})| < v_{\text{thresh}}, \quad |\ddot{\mathbf{p}}*{\text{uav}}(t*{\text{switch}})| < a_{\text{thresh}} $$

其中 $v_{\text{thresh}} = 0.1$ m/s，$a_{\text{thresh}} = 0.1$ m/s²，确保切换时无人机接近静止状态。

## 5.3.5 成功判据与失败回退策略

### 5.3.5.1 多层次成功判据

定义任务成功的充要条件为多层次判据的逻辑合取：

$$ \Phi_{\text{success}} = \Phi_{\text{det}} \land \Phi_{\text{pos}} \land \Phi_{\text{stable}} $$

**检测成功判据**：

$$ \Phi_{\text{det}} = \left( c_{\text{det2}} \geq \theta_{\text{conf}} \right) \land \left( \text{IoU}(\mathcal{D}*{\text{det2}}, \mathcal{D}*{\text{det1}}) > \theta_{\text{IoU}} \right) $$

其中 $c_{\text{det2}}$ 为二次检测置信度，$\theta_{\text{conf}} = 0.5$，$\theta_{\text{IoU}} = 0.3$。

**位姿精度判据**：

$$ \Phi_{\text{pos}} = \left( |\mathbf{p}*{\text{uav}} - \mathbf{p}*{\text{opt}}| < \epsilon_{\text{fine}} \right) \land \left( |e_{\text{yaw}}| < \epsilon_{\text{yaw}} \right) $$

**稳定性判据**：要求在时间窗口 $T_{\text{stable}}$ 内持续满足上述条件

$$ \Phi_{\text{stable}} = \forall t \in [t_{\text{now}} - T_{\text{stable}}, t_{\text{now}}], \left( \Phi_{\text{det}}(t) \land \Phi_{\text{pos}}(t) \right) $$

其中 $T_{\text{stable}} = 2.0$ s。

### 5.3.5.2 失败回退策略设计

当二次检测失败（$\Phi_{\text{det2}} = \text{false}$）时，系统执行分层回退策略：

**策略1：局部区域继续探索**

若区域内仍存在未探索前沿点（$|\mathcal{F}_{\text{sem}}| > 0$），则返回探索状态：

$$ \delta_{\text{loop}}(\text{DETECT}*2, e*{\text{det2_fail}}) = \text{EXPLORE} \quad \text{if } |\mathcal{F}_{\text{sem}}| > 0 $$

探索优先级调整为优先访问目标物体附近的前沿点：

$$ \text{priority}(\mathcal{C}_j) = \frac{1}{|\mathbf{c}*j - \hat{\mathbf{p}}*{\text{obj}}| + \epsilon} $$

其中 $\mathcal{C}_j$ 为前沿簇，$\mathbf{c}_j$ 为簇中心，$\epsilon$ 为正则化常数。

**策略2：扩展搜索区域**

若局部区域探索完成但检测仍失败，扩展包围盒边界：

$$ \mathcal{B}*k^{\text{expand}} = \left{ \mathbf{p} \in \mathbb{R}^3 \mid \mathbf{b}*{\min}^k - \delta_{\text{expand}} \mathbf{1} \leq \mathbf{p} \leq \mathbf{b}*{\max}^k + \delta*{\text{expand}} \mathbf{1} \right} $$

其中 $\delta_{\text{expand}}$ 为扩展边距（通常取1.0m）。

**策略3：任务失败宣告**

若满足以下任一条件，宣告任务失败：

$$ \Phi_{\text{failure}} = \left( |\mathcal{F}*{\text{sem}}^{\text{expand}}| = 0 \right) \lor \left( t - t*{\text{start}} > T_{\text{max}} \right) \lor \left( L_{\text{path}} > L_{\text{max}} \right) $$

其中 $\mathcal{F}*{\text{sem}}^{\text{expand}}$ 为扩展区域内的前沿点集合，$T*{\text{max}}$ 为最大任务时长，$L_{\text{max}}$ 为最大路径长度。

### 5.3.5.3 失败原因诊断与记录

为支持后续分析，系统记录失败原因码 $r_{\text{fail}} \in \mathbb{N}$：

$$ r_{\text{fail}} = \begin{cases} 1 & \text{FRONTIER_EXHAUSTED：前沿点耗尽} \ 2 & \text{DETECTION_TIMEOUT：检测超时} \ 3 & \text{NAVIGATION_FAILURE：导航失败} \ 4 & \text{VERIFICATION_FAILURE：二次验证失败} \ 5 & \text{RESOURCE_LIMIT：资源限制（时间/路径）} \end{cases} $$

失败诊断信息包含：

$$ \mathcal{R}*{\text{fail}} = {r*{\text{fail}}, t_{\text{fail}}, \mathbf{p}_{\text{fail}}, {\mathcal{D}*i}, \mathcal{M}*{\text{log}}} $$

其中 $t_{\text{fail}}$ 为失败时刻，$\mathbf{p}_{\text{fail}}$ 为失败位置，${\mathcal{D}*i}$ 为检测历史，$\mathcal{M}*{\text{log}}$ 为日志消息。



