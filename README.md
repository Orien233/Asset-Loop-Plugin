# Asset-Loop-Plugin

宿主 Coding Agent 负责分析参考图、编写生成器、评估反馈和修订源码。工作流与生成器契约见 [SKILL.md](SKILL.md)。本插件无需模型账号。当前适配直立带把手的容器。

## 安装和使用

在仓库根目录使用 Python 3.10 及以上版本。基础安装支持纯几何检查。可选依赖组为 mujoco、isaac_usd 和 dual。安装双后端后可执行以下命令。

~~~sh
python -m pip install -e ".[dual]"
asset-loop inspect
asset-loop fetch-refs --category mug --queries "stoneware mug,glass mug" --count 8 --out runs/refs
asset-loop eval --generator examples/mug.py --backend geometry_only --count 3 --out runs/shape
asset-loop eval --generator examples/mug.py --backend dual --count 3 --out runs/preview
asset-loop export --generator examples/mug.py --count 3 --out runs/library
~~~

源码目录中也可以用 `python -m asset_loop`。每次使用空输出目录。子进程与宿主共享权限，请在隔离环境中评测未经信任的源码。无显示器 Linux 默认使用 OSMesa，需要对应的系统库，也可设置 MUJOCO_GL=egl。

CLI 的 stdout 为单个 JSON 对象。命令错误返回非零退出码。评测完成后比较 passed 与 total，按 feedback.json 的失败项和 results.json 的完整记录迭代。资产路径相对于本轮输出目录。mujoco 与 dual 评测额外写出 overview.jpg。export 跳过渲染，manifest.json 的 assets 只列通过的资产，失败项可在 results.json 中排查。

geometry_only 只检查几何并输出 OBJ 和元数据。isaac_usd 直接使用联集质量、主惯量及局部凸包写出 OpenUSD 并校验 Schema，不运行 Isaac Sim。dual 在 MuJoCo 门禁通过后从同一模型导出 USD。运行 `python scripts/smoke.py` 可离线检查示例。

## 在 MuJoCo 场景中复用

双后端通过验收的每个样本的 `models/assets/0000/` 等目录包含纯资产 `asset.xml`、所需 OBJ、测试场景 `scene.xml`、`metadata.json` 和 `asset.usdc`。复制资产时保留 OBJ 相对路径。直接加载纯资产时物体固定在局部原点。下例使用 MuJoCo 3.17 的 MjSpec 接入两个自由刚体。

```python
from pathlib import Path
import json
import mujoco

path = Path("runs/preview/models/assets/0000/asset.xml").resolve()
meta = json.loads(path.with_name("metadata.json").read_text(encoding="utf8"))
parent = mujoco.MjSpec()  # 实际使用时可以换成机器人场景
children = []
for i in range(2):
    child = mujoco.MjSpec.from_file(str(path))
    children.append(child)
    child.meshdir = str(path.parent)
    child.worldbody.first_body().add_freejoint()
    frame = parent.worldbody.add_frame(pos=[0, i * .2, .1])
    parent.attach(child, prefix=f"cup{i}_", frame=frame)
model = parent.compile()
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
print(data.site("cup0_" + meta["sites"]["rim_center"]["name"]).xpos)
```

也可从 `asset_loop` 导入 `assembly`，使用 `assembly.build_scene` 创建 XML 测试外壳，或用 `assembly.add_instance` 向已有 XML 添加实例。此接口用传入的 prefix 替换资产前缀。MjSpec.attach 会在资产前缀前追加实例前缀。测试场景生成后独立保存，修改资产后需重新组装。

报告的 scene、asset、usd.path 均为相对于 results.json 所在目录的 POSIX 路径。迁移时复制整个轮次目录。USD 导出默认处理单件资产，多实例时通过 body_name 选择一个杯体并指定独立的输出路径。

四个隐藏 site 位于第 4 组。杯底、杯口和把手中心来自局部几何，抓取轴位置取把手中段估计值，局部 X 轴朝把手外侧。metadata.json 中的 handle_grasp_axes 与 MJCF xyaxes 一致，前后三个数分别表示 site 的 X 和 Y 轴在杯体局部坐标系中的方向，Z 轴由叉乘得到。世界姿态请读 data.site_xmat。实际夹爪位姿需要下游规划。碰撞类使用 1/1 掩码和 condim 6，接触结果也取决于另一接触体的参数。材质在 MJCF 和 USD 中共享 metallic 和 roughness，渲染效果取决于渲染器。

## 验收范围

- 通用物理检查包含质量、惯量、碰撞及 1 ms、2 ms 步长下的落桌和侧推。正值格式 solref 的时间常数至少为 4 ms。测试地板单独使用 solref 为 0.006 和 1。
- 另以 2 ms 步长从 30° 释放，最低点距桌面 12 mm。数值异常计入失败，能否恢复直立单独报告。
- 容器检查包含开放容腔、把手连接和碰撞容腔采样。把手的 XZ 投影孔洞中心必须畅通，沿 Y 的采样射线至少 90% 畅通。这是项目内的近似阈值。局部凸包仍可能侵入靠近杯壁的区域。
- USD 路由导出 `asset.usdc`，检查刚体、质量、惯量、碰撞和材质绑定。

挂杆、抓取等任务目前不作为默认验收。局部凸包、容腔采样及摩擦值是近似模型，需要按品类和接触材料校准。基础检查通过并不代表完成 NVIDIA SimReady 全量认证。当前适配器只支持带把手的容器，扩展其他品类需要增加相应接口和检查。

来源与许可见 [NOTICE.md](NOTICE.md)。

运行 `python -m unittest discover -s tests -v` 可检查双实例接触、MjSpec 接入、把手封堵、材质和质量等行为。

可选抓放实验使用 DexJoCo 的 Panda 机械臂模型，在内存中加入手指驱动器和桌面。运行 `python scripts/panda_pick.py <panda_hand.xml> <asset.xml>`，从上方夹持杯沿，抬升并横移 50 mm 后松开。通过条件包括抬升超过 70 mm、抬升和搬运采样时双指接触、释放后接触桌面、水平误差小于 20 mm、高度误差小于 10 mm、倾角小于 10° 且无仿真警告。
