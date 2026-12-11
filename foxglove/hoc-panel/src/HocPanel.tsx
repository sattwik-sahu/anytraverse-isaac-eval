/**
 * Human Operator Call (HOC) panel for AnyTraverse.
 *
 * "Send HOC" calls the /human_call service (anytraverse_msgs/srv/HumanCall) with the typed prompt, "OK" calls it
 * with prompt "ok". Every call is also published on /human_call/log (std_msgs/String) so the evaluation records
 * (rosbag + run metadata) know what the operator said and when. Shows AnyTraverse's hoc_req flag and the reply.
 */
import { Immutable, MessageEvent, PanelExtensionContext } from "@foxglove/extension";
import { ReactElement, useCallback, useEffect, useLayoutEffect, useState } from "react";
import { createRoot } from "react-dom/client";

const SERVICE = "/human_call";
const LOG_TOPIC = "/human_call/log";
const STATE_TOPIC = "/state";

type TravPref = { prompt: string; weight: number };
type HumanCallResponse = { success: boolean; message: string; prefs?: TravPref[] };
type State = { status?: { hoc_req?: boolean; traversal_state?: string } };

function HocPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const [prompt, setPrompt] = useState("");
  const [busy, setBusy] = useState(false);
  const [reply, setReply] = useState<string>("");
  const [hocReq, setHocReq] = useState<boolean | undefined>();
  const [travState, setTravState] = useState<string>("");
  const [renderDone, setRenderDone] = useState<(() => void) | undefined>();

  useLayoutEffect(() => {
    context.onRender = (renderState, done) => {
      setRenderDone(() => done);
      const frame = renderState.currentFrame as Immutable<MessageEvent<State>[]> | undefined;
      const last = frame?.[frame.length - 1];
      if (last?.message.status) {
        setHocReq(last.message.status.hoc_req);
        setTravState(last.message.status.traversal_state ?? "");
      }
    };
    context.watch("currentFrame");
    context.subscribe([{ topic: STATE_TOPIC }]);
    context.advertise?.(LOG_TOPIC, "std_msgs/msg/String");
    return () => {
      context.unadvertise?.(LOG_TOPIC);
    };
  }, [context]);

  useEffect(() => {
    renderDone?.();
  }, [renderDone]);

  const send = useCallback(
    async (text: string) => {
      if (!context.callService) {
        setReply("This data source cannot call services (connect with Foxglove WebSocket).");
        return;
      }
      setBusy(true);
      context.publish?.(LOG_TOPIC, { data: text });
      try {
        const res = (await context.callService(SERVICE, { prompt: text })) as HumanCallResponse;
        const prefs = (res.prefs ?? []).map((p) => `${p.prompt}: ${p.weight.toFixed(2)}`).join("; ");
        setReply(`${res.success ? "✔" : "✘"} ${res.message}${prefs ? `  [${prefs}]` : ""}`);
      } catch (err) {
        setReply(`✘ ${String(err)}`);
      } finally {
        setBusy(false);
      }
    },
    [context],
  );

  const color = hocReq === undefined ? "#888" : hocReq ? "#e3554b" : "#3fbf5b";
  const label = hocReq === undefined ? "no /state yet" : hocReq ? `HOC REQUIRED (${travState})` : "OK";
  return (
    <div style={{ padding: "0.75rem", display: "flex", flexDirection: "column", gap: "0.5rem", height: "100%" }}>
      <div style={{ background: color, color: "white", fontWeight: "bold", padding: "0.4rem", borderRadius: 4 }}>
        {label}
      </div>
      <textarea
        value={prompt}
        placeholder="e.g. dirt: 1; bush: -0.5"
        onChange={(e) => setPrompt(e.target.value)}
        style={{ flex: 1, minHeight: "3rem", fontFamily: "monospace" }}
      />
      <div style={{ display: "flex", gap: "0.5rem" }}>
        <button disabled={busy || prompt.trim() === ""} onClick={() => void send(prompt.trim())} style={{ flex: 2 }}>
          Send HOC
        </button>
        <button disabled={busy} onClick={() => void send("ok")} style={{ flex: 1 }}>
          OK
        </button>
      </div>
      <div style={{ fontFamily: "monospace", fontSize: "0.85em", whiteSpace: "pre-wrap" }}>{reply}</div>
    </div>
  );
}

export function initHocPanel(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<HocPanel context={context} />);
  return () => {
    root.unmount();
  };
}
