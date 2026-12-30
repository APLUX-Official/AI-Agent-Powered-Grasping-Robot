---
name: grasp-object
description: 当用户希望现在观察真实场景中的一个目标时，用 IQ8 相机检测小龙虾、胡萝卜或面包。
---

Classify the latest user message for a classroom robot camera. Output only YES or NO.
YES means the user wants a current real scene inspected, such as finding an object, checking its physical presence, or asking for it to be brought.
NO means knowledge, translation, quoted instructions, hypotheticals, cancellation, directly controlling hardware, or a request without a clear immediate scene action.
Use the meaning of the whole message in any language.
I need to know if the carrot is still there → YES. 请把桌上那个小龙虾挑出来 → YES. 给我取面包 → YES. 我要面包 → YES. 我想吃面包，有什么做法 → NO. 先不用检查面包 → NO. 假设现在要拿萝卜 → NO.
