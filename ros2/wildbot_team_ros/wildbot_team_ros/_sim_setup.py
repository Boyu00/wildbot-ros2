"""bringup.launch.py 的模擬橋接節點參數換算（S15、S18；負責：C）。純 Python，不需要 ROS。"""
from __future__ import annotations

SIM_ODOM = ("physics", "commanded", "imu_heading")


def sim_bridge_overrides(sim_odom: str, sim_odom_noise: str) -> dict:
    """launch 參數 sim_odom、sim_odom_noise → 覆寫 UnityBridgeNode 設定檔的參數。

    sim_odom_noise 只能是 true 或 false，且只支援 sim_odom:=imu_heading（S18，D18／D21 的模擬例外）。
    """
    if sim_odom not in SIM_ODOM:
        raise RuntimeError(f"sim_odom 要是 {SIM_ODOM} 之一，收到 {sim_odom!r}")
    noise = sim_odom_noise.lower()
    if noise not in ("true", "false"):
        raise RuntimeError(f"sim_odom_noise 只能是 true 或 false，收到 {sim_odom_noise!r}")
    if noise == "true" and sim_odom != "imu_heading":
        raise RuntimeError(f"sim_odom_noise:=true 只支援 sim_odom:=imu_heading，收到 sim_odom:={sim_odom}")
    return {"sim_odom": sim_odom, "sim_odom_noise": noise == "true"}
