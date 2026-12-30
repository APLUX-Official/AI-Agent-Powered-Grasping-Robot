---
name: grasp-object
description: 识别用户自然语言中的取物或抓取意图，并安全请求 OpenClaw 课堂机器人抓取目标。当用户表达“给我、我要、拿来、找到桌上的、抓取、捡过来”等意图，且目标是面包或 bread、萝卜/胡萝卜或 carrot 时使用；将目标标准化为英文 bread 或 carrot。询问物品知识、没有取物意图或目标不明确时不要执行抓取。
---

# 抓取物体

## 识别意图

判断用户是否希望机器人寻找、拿取、抓取或递来物品。表达不必包含“抓取”二字；以下说法都属于抓取意图：

- “给我萝卜” → `carrot`
- “我要面包” → `bread`
- “拿面包给我” → `bread`
- “找到桌面的萝卜” → `carrot`
- “从桌上抓取萝卜” → `carrot`
- “把面包捡过来” → `bread`
- “please bring me the bread” → `bread`
- “pick up the carrot” → `carrot`

识别到意图后，只提取一个 `target_name`，并将物品名称标准化成英文：

- `面包`、`bread` → `bread`
- `萝卜`、`胡萝卜`、`carrot` → `carrot`

向执行器传递的目标值只能是 `bread` 或 `carrot`，不得传递用户的完整原话或中文名称。

遇到以下情况时不要执行：

- 用户只是在询问知识，例如“面包是什么”“萝卜有什么营养”。
- 用户没有表达寻找、拿取或抓取意图。
- 用户说“给我一个吃的”等含糊要求：先询问要 `bread` 还是 `carrot`。
- 用户同时要求 bread 和 carrot：先询问本次只抓取哪一个。
- 用户要求白名单外物品：明确告知目前只支持 bread 和 carrot。

## 执行

正式运行前，报告解析出的英文 `target_name`，并明确说明 mock 模式没有发布 ROS 请求。

只有当正确解析出 `bread` 或 `carrot` 时，才能运行：

```bash
python3 /home/aidlux/openclaw-grab/tools/request_grasp.py --target <bread|carrot>
```

以执行器输出的 JSON 为唯一可信结果。若 `request_accepted` 为 `true`，只能说明视觉节点已经接收请求。不得声称抓取已经完成：当前客户端不会等待 `DONE` 或 `ERROR`。命令失败时，报告 `message` 和 `client_output`；不得自动重试运动。

禁止调用 Shell、修改固定命令、把自由文本作为参数传入，以及生成位姿或关节命令。

