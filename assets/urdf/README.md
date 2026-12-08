# Assets — URDF

权威机载 URDF 来源（已核实匹配本机 `G2A` + `t2v2` + `crsB` + `omnipicker`）：
`/home/agi/app/share/genie_robot_description/urdf/G2_t2v2_crsB/G2_t2v2_crsB_omnipicker.urdf`

使用根目录脚本同步 URDF 与引用的 67 个 STL mesh 到本目录：

```bash
./scripts/sync_urdf_from_g2.sh agi@192.168.12.135
```
