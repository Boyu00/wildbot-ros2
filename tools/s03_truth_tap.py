"""S03 驗收用的真值側錄（決策 D12：只給驗收腳本，不進控制迴路）。

坐在 Unity 與 UnityBridgeNode 的 LiDAR 連線中間：Unity 連到本程式的 9092，本程式原封不動轉送到
橋接節點的 --forward 埠（bridge 的 lidar_port 要改成它），順手把訊息裡的雷射世界座標與朝向寫進檔案。
先啟動本程式與橋接節點，順序不拘。
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import time

import websockets

_KEYS = ("scannerX", "scannerZ", "scannerForwardX", "scannerForwardZ")


def _record(raw, path: str) -> None:
    try:
        msg = json.loads(raw)["msg"]
        data = {k: float(msg[k]) for k in _KEYS}
    except (ValueError, KeyError, TypeError):
        return  # 不是掃描訊息（例如其他 op）：照樣轉送，不記錄
    data["time"] = time.time()
    with open(path + ".tmp", "w", encoding="utf-8") as f:
        json.dump(data, f)
    os.replace(path + ".tmp", path)


async def _serve(args) -> None:
    url = f"ws://127.0.0.1:{args.forward}"

    async def handler(unity, *_):
        try:
            bridge = await websockets.connect(url, max_size=None, compression=None)
        except OSError:
            return  # 橋接節點還沒起來：斷開，Unity 每 3 s 會重連
        try:
            async def to_bridge():
                async for raw in unity:
                    _record(raw, args.out)
                    await bridge.send(raw)

            async def to_unity():
                async for raw in bridge:
                    await unity.send(raw)

            tasks = [asyncio.create_task(to_bridge()), asyncio.create_task(to_unity())]
            _, pending = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in pending:
                task.cancel()
        finally:
            await bridge.close()

    async with websockets.serve(handler, "0.0.0.0", args.listen, max_size=None, compression=None):
        print(f"側錄中：{args.listen} → {url}，真值寫到 {args.out}", flush=True)
        await asyncio.Future()


def main() -> None:
    parser = argparse.ArgumentParser(description="S03 真值側錄")
    parser.add_argument("--listen", type=int, default=9092)
    parser.add_argument("--forward", type=int, default=19092)
    parser.add_argument("--out", default="/tmp/s03_truth.json")
    try:
        asyncio.run(_serve(parser.parse_args()))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
