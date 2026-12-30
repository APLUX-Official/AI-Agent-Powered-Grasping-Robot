import { execFile } from "node:child_process";
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { promisify } from "node:util";

const run = promisify(execFile);
const workspace = "/home/arduino/openclaw-grap-jazzy";
// GenieX loads its NPU model lazily. A request that arrives while the model is
// still being loaded (after a reboot, or after a long idle) can take about
// 20-30 s, so the intent check must wait longer than that cold load.
const intentTimeoutMs = 60_000;
const submitTimeoutMs = 15_000;
const targetNames = {
  bread: /面包|\bbread\b/i,
  carrot: /萝卜|\bcarrots?\b/i,
  crayfish: /小龙虾|\bcrayfish\b/i,
};
const targets = Object.keys(targetNames);
const assistantPrompt = "你是 IQ8 课堂助手。使用用户的语言简洁回答。只报告有依据的操作和结果。";
const textOnly = {
  toolsAllow: [],
  systemPrompt: `${assistantPrompt} 给出一句有意义的自然语言回答。用户取消请求时，简短确认。没有相机数据时，不能断言桌面上有什么。`,
};
const chooseOne = "一次只提交一个目标。请告诉我这次要检测哪个。";
const nameOne = "请从面包、胡萝卜或小龙虾中指定一个检测目标。";
// The small on-device model sometimes misjudges such a plain request (it
// answered NO for 给我取面包) or answers off-format, for example by carrying out
// a translation it was asked about. A message that only asks the robot for one
// object is unambiguous, so it does not depend on that answer.
const fetchRequest = /^(?=.{0,8}(?:给我|替我|为我|帮我|麻烦|劳驾|要|取|拿|来|找|抓|看))(?:请|麻烦|帮我|劳驾)*(?:(?:给我|替我|为我)|(?:我?(?:想要|要)))?(?:(?:取|拿|来|找|抓)(?:一下|一点)?|看看|看一下)?(?:一个|一块|一根|一份|一只|点|一点|些|一些)?(?:面包|胡萝卜|萝卜|小龙虾)(?:吧|呢|啊|呀|啦|喽|了)?(?:[，,]?\s*谢谢)?[。！!～~]*$/;

function namedTargets(message) {
  return targets.filter((target) => targetNames[target].test(message));
}

// Resolves to YES, NO, or INVALID with the raw answer.
async function classifySceneInspection(provider, instructions, message) {
  const url = `${provider.baseUrl.replace(/\/$/, "")}/chat/completions`;
  const response = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({
      model: provider.models[0].id,
      messages: [
        { role: "system", content: instructions },
        { role: "user", content: message },
      ],
      temperature: 0,
      max_tokens: 8,
      stream: false,
    }),
    signal: AbortSignal.timeout(intentTimeoutMs),
  });
  if (!response.ok) {
    throw new Error(`GenieX intent classification returned HTTP ${response.status}`);
  }
  const result = await response.json();
  const content = String(result.choices?.[0]?.message?.content ?? "").trim();
  if (/^yes\b/i.test(content)) return "YES";
  if (/^no\b/i.test(content)) return "NO";
  return `INVALID ${JSON.stringify(content)}`;
}

async function submitDetection(target) {
  try {
    const command = 'source tools/ros_environment.sh && openclaw_source_ros_environment "$PWD" && exec python3 tools/request_grasp.py "$@"';
    await run("/bin/bash", ["-c", command, "iq8-vision", "--target", target], {
      cwd: workspace,
      env: {
        ...process.env,
        ROS_DISTRO: "jazzy",
        ROS_DOMAIN_ID: "74",
        ROS_AUTOMATIC_DISCOVERY_RANGE: "LOCALHOST",
      },
      timeout: submitTimeoutMs,
    });
    const name = { bread: "面包", carrot: "胡萝卜", crayfish: "小龙虾" }[target];
    return `好，已经请相机找${name}了。`;
  } catch (error) {
    const reason = error.stdout?.trim() || error.stderr?.trim() || error.message;
    return `视觉检测请求失败。${reason}`;
  }
}

export default {
  id: "iq8-vision",
  name: "IQ8 Vision",
  description: "Submit a target to the IQ8 Jazzy vision workflow.",
  register(api) {
    const provider = api.config.models.providers.geniex;
    const skillPath = join(api.config.agents.defaults.workspace, "skills", "grasp-object", "SKILL.md");
    api.on("before_agent_reply", async ({ cleanedBody }) => {
      const candidates = namedTargets(cleanedBody);
      const plainRequest = fetchRequest.test(cleanedBody);
      try {
        const skill = readFileSync(skillPath, "utf8");
        const instructions = skill.replace(/^---\r?\n[\s\S]*?\r?\n---\r?\n/, "").trim();
        const decision = await classifySceneInspection(provider, instructions, cleanedBody);
        if (decision.startsWith("INVALID")) {
          api.logger.warn(`IQ8 intent classifier answered off-format: ${decision.slice(8)}`);
        }
        // A plain request overrides a wrong NO; an off-format answer falls back to it.
        if (decision !== "YES" && !plainRequest) return;
      } catch (error) {
        if (error.code === "ENOENT") {
          if (candidates.length) {
            return { handled: true, reply: { text: "请先按课程手册安装 grasp-object Skill，再试一次。" } };
          }
          return;
        }
        api.logger.warn(`IQ8 intent classification failed: ${error.message}`);
        if (plainRequest && candidates.length === 1) {
          return { handled: true, reply: { text: await submitDetection(candidates[0]) } };
        }
        if (candidates.length) {
          return { handled: true, reply: { text: "相机请求的意图判断未完成，本次未发送视觉检测请求。" } };
        }
        return;
      }
      if (!candidates.length) return { handled: true, reply: { text: nameOne } };
      const text = candidates.length === 1 ? await submitDetection(candidates[0]) : chooseOne;
      return { handled: true, reply: { text } };
    }, { eligibleTriggers: ["user"], timeoutMs: intentTimeoutMs + submitTimeoutMs + 2_000 });

    api.on("before_prompt_build", () => textOnly);
  },
};
