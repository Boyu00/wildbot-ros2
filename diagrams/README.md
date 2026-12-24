# 圖總覽

`.puml` 是原始檔，PNG 由 PlantUML 產生（1.2026.10，需要 Java、Graphviz 與中文字型）。`python tools/check_diagrams.py` 會檢查圖與程式是否一致。

```bash
java -DPLANTUML_LIMIT_SIZE=16384 -jar "$PLANTUML_JAR" -charset UTF-8 "./diagrams/*.puml"
```

標題後的 A、B、C 是分工代號：A 視覺與抓取、B 導航與過橋、C 平台與開門。

在 VS Code 用 Markdown 預覽（Ctrl+Shift+V）或在 GitHub 上開這個檔案，就能直接看到所有圖。

## 架構規格

### 元件圖：總覽與介面表（C）

![元件圖總覽](component_architecture.png)

### 元件圖：任務執行（C；偵測 A、導航 B）

![任務元件圖](component_mission.png)

### 元件圖：賽前自動建圖（B）

![建圖元件圖](component_mapping.png)

### 元件圖：障礙處理（B）

![障礙處理元件圖](component_obstacles.png)

### 類別圖（各套件負責人）

灰色虛線框 `<<ref>>` 表示完整定義在另一張類別圖。

**核心契約：共用型別、行為、安全**

![核心類別圖](class_core.png)

**任務邏輯：狀態機、下一步規則、目標記憶**

![任務類別圖](class_mission.png)

**任務節點：ROS 2 介接**

![任務節點類別圖](class_mission_ros.png)

**巡邏與搜尋**

![巡邏與搜尋類別圖](class_coverage.png)

**探索目標代理與脫困**

![探索與脫困類別圖](class_explore.png)

**障礙處理**

![障礙處理類別圖](class_obstacles.png)

**感知：偵測、定位與地標**

![感知類別圖](class_perception.png)

**模擬專用：UnityBridgeNode**

![模擬類別圖](class_unity.png)

### 部署圖（C）

![部署圖](deployment_sim_real.png)

### 任務狀態機（C；模擬與實車共用）

![任務狀態機](state_mission_fsm.png)

### 系統運作流程（C）

![系統運作流程](activity_system_flow.png)

## 行為時序

### 抓取目標並送回（A＋C；模擬任務一抓熊貓、實車抓鋁罐）

![抓取目標時序圖](sequence_target_grasp.png)

### 過橋（B）

![過橋時序圖](sequence_bridge.png)

### 開門（C）

![開門時序圖](sequence_door.png)

