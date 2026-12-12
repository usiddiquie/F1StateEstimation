/**
 * A web worker that runs one filter: the other half of WorkerBank's
 * FilterWorker, in the page.
 *
 * It is sent the map once, then "start" (again each time the filters start
 * again), then batches of inputs. It answers each "start" and each batch with
 * what the screen is shown of its filter and what it has to report.
 */
import { SegmentIndex } from "../sim/segmentIndex";
import { FilterRunner } from "./filterRunner";
import { estimatorKind } from "./kinds";
import type { FromWorker, ToWorker } from "./workerBank";

let map: SegmentIndex<unknown> | null = null;
let runner: FilterRunner | null = null;
let run = -1;

self.onmessage = (e: MessageEvent<ToWorker>) => {
  const msg = e.data;
  switch (msg.type) {
    case "map":
      map = new SegmentIndex(msg.segments, msg.cellSize);
      return;
    case "start":
      run = msg.run;
      runner = new FilterRunner(estimatorKind(msg.id), { ...msg.context, map: map! }, msg.start);
      break;
    case "inputs":
      // inputs from before the last start are for a filter that is gone
      if (msg.run === run) for (const input of msg.inputs) runner!.take(input);
      break;
  }
  const reply: FromWorker = { replyTo: msg.type, run, snapshot: runner!.snapshot(), report: runner!.takeReport() };
  // the particles are moved to the page, not copied
  const transfer = reply.snapshot.particles ? [reply.snapshot.particles.buffer] : [];
  self.postMessage(reply, { transfer });
};
