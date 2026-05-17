#!/usr/bin/env node

import fs from "node:fs";
import path from "node:path";

function usage() {
	console.log(
		[
			"Usage:",
			"  node autoresearch/benchmark.mjs --trace /tmp/teleop_latency_trace.jsonl",
			"",
			"Options:",
			"  --trace <path>      Input trace JSONL file (required)",
			"  --min-samples <n>   Minimum valid samples required (default: 50)",
			"  --json-out <path>   Optional output path for raw JSON report",
			"  --results-tsv <path> Optional TSV log path (autoresearch-style)",
			"  --run-tag <tag>      Run label for TSV row (default: timestamp)",
			"  --status <status>    keep|discard|crash (default: keep)",
			"  --description <text> Short experiment note for TSV",
			"  --baseline-p95 <ms>  Baseline end-to-end p95 latency in ms",
		].join("\n"),
	);
}

function parseArgs(argv) {
	const out = {
		trace: "",
		minSamples: 50,
		jsonOut: "",
		resultsTsv: "",
		runTag: "",
		status: "keep",
		description: "",
		baselineP95: Number.NaN,
	};

	for (let i = 0; i < argv.length; i += 1) {
		const arg = argv[i];
		if (arg === "--trace") {
			out.trace = argv[i + 1] || "";
			i += 1;
		} else if (arg === "--min-samples") {
			out.minSamples = Number.parseInt(argv[i + 1] || "50", 10);
			i += 1;
		} else if (arg === "--json-out") {
			out.jsonOut = argv[i + 1] || "";
			i += 1;
		} else if (arg === "--results-tsv") {
			out.resultsTsv = argv[i + 1] || "";
			i += 1;
		} else if (arg === "--run-tag") {
			out.runTag = argv[i + 1] || "";
			i += 1;
		} else if (arg === "--status") {
			out.status = (argv[i + 1] || "").toLowerCase();
			i += 1;
		} else if (arg === "--description") {
			out.description = argv[i + 1] || "";
			i += 1;
		} else if (arg === "--baseline-p95") {
			out.baselineP95 = Number.parseFloat(argv[i + 1] || "NaN");
			i += 1;
		} else if (arg === "-h" || arg === "--help") {
			usage();
			process.exit(0);
		} else {
			console.error(`Unknown argument: ${arg}`);
			usage();
			process.exit(2);
		}
	}

	if (!out.trace) {
		console.error("Missing required --trace argument.");
		usage();
		process.exit(2);
	}
	if (!Number.isFinite(out.minSamples) || out.minSamples <= 0) {
		console.error("--min-samples must be a positive integer.");
		process.exit(2);
	}
	if (!["keep", "discard", "crash"].includes(out.status)) {
		console.error("--status must be one of keep|discard|crash.");
		process.exit(2);
	}
	return out;
}

function tsvEscape(value) {
	const s = String(value ?? "");
	return s.replace(/[\t\n\r]/g, " ");
}

function appendResultsRow(resultsPath, row) {
	const header = [
		"run_tag",
		"capture_to_publish_p95_ms",
		"capture_to_publish_p99_ms",
		"capture_to_process_p95_ms",
		"process_to_publish_p95_ms",
		"publish_period_p95_ms",
		"rows_total",
		"status",
		"description",
	].join("\t");

	if (!fs.existsSync(resultsPath)) {
		fs.writeFileSync(resultsPath, `${header}\n`, "utf8");
	}

	const line = [
		row.run_tag,
		row.capture_to_publish_p95_ms,
		row.capture_to_publish_p99_ms,
		row.capture_to_process_p95_ms,
		row.process_to_publish_p95_ms,
		row.publish_period_p95_ms,
		row.rows_total,
		row.status,
		row.description,
	]
		.map(tsvEscape)
		.join("\t");

	fs.appendFileSync(resultsPath, `${line}\n`, "utf8");
}

function percentile(sorted, p) {
	if (sorted.length === 0) return Number.NaN;
	if (sorted.length === 1) return sorted[0];
	const idx = (sorted.length - 1) * p;
	const lo = Math.floor(idx);
	const hi = Math.ceil(idx);
	if (lo === hi) return sorted[lo];
	const frac = idx - lo;
	return sorted[lo] + frac * (sorted[hi] - sorted[lo]);
}

function summarizeMs(values) {
	const sorted = values.slice().sort((a, b) => a - b);
	const count = sorted.length;
	if (count === 0) {
		return { count: 0 };
	}
	const sum = sorted.reduce((acc, v) => acc + v, 0);
	return {
		count,
		min_ms: sorted[0],
		mean_ms: sum / count,
		p50_ms: percentile(sorted, 0.5),
		p95_ms: percentile(sorted, 0.95),
		p99_ms: percentile(sorted, 0.99),
		max_ms: sorted[count - 1],
	};
}

function ms(ns) {
	return ns / 1e6;
}

function safeStageMs(endNs, startNs) {
	if (!Number.isFinite(endNs) || !Number.isFinite(startNs) || endNs < startNs) {
		return Number.NaN;
	}
	return ms(endNs - startNs);
}

function buildRecommendations(report) {
	const recs = [];
	const captureToProcess = report.metrics.capture_to_process_ms;
	const processToPublish = report.metrics.process_to_publish_ms;
	const endToEnd = report.metrics.capture_to_publish_ms;
	const publishPeriod = report.metrics.publish_period_ms;

	if (captureToProcess.count > 0 && processToPublish.count > 0) {
		if (captureToProcess.p95_ms > processToPublish.p95_ms * 1.2) {
			recs.push(
				"Vision stage dominates p95 latency. Lower camera resolution, increase MediaPipe tracking confidence stability, or move capture/process to a dedicated thread.",
			);
		} else if (processToPublish.p95_ms > captureToProcess.p95_ms * 1.2) {
			recs.push(
				"Post-detection stage dominates p95 latency. Increase publish_hz, reduce smoothing (ema_alpha), and remove blocking work from the control loop.",
			);
		}
	}

	if (publishPeriod.count > 0 && publishPeriod.p95_ms > 120.0) {
		recs.push(
			"Publish interval p95 is high (>120 ms). Raise publish_hz and check for periodic stalls in camera read or service calls.",
		);
	}

	if (endToEnd.count > 0 && endToEnd.p95_ms > 150.0) {
		recs.push(
			"End-to-end p95 is above 150 ms. Prioritize reducing per-frame processing time and publish gating interval.",
		);
	}

	if (recs.length === 0) {
		recs.push(
			"No single dominant stage found. Focus on jitter reduction (p99) by isolating camera I/O, keeping control loop non-blocking, and pinning CPU resources.",
		);
	}
	return recs;
}

function loadTrace(tracePath) {
	const raw = fs.readFileSync(tracePath, "utf8");
	const lines = raw.split(/\r?\n/);
	const rows = [];
	let invalidLines = 0;

	for (const line of lines) {
		const s = line.trim();
		if (!s) continue;
		try {
			const obj = JSON.parse(s);
			rows.push(obj);
		} catch {
			invalidLines += 1;
		}
	}

	return { rows, invalidLines };
}

function analyze(rows) {
	const captureToProcess = [];
	const processToPublish = [];
	const captureToPublish = [];
	const loopTotal = [];
	const publishPeriod = [];

	let trackedAny = 0;
	let publishedCount = 0;
	let lastPublishDoneNs = Number.NaN;

	for (const row of rows) {
		const loopStartNs = Number(row.loop_start_ns);
		const frameReadyNs = Number(row.frame_ready_ns);
		const processDoneNs = Number(row.process_done_ns);
		const publishDoneNs = Number(row.publish_done_ns);
		const published = Boolean(row.published);
		const leftTracking = Boolean(row.left_tracking_valid);
		const rightTracking = Boolean(row.right_tracking_valid);

		if (leftTracking || rightTracking) {
			trackedAny += 1;
		}

		const a = safeStageMs(processDoneNs, frameReadyNs);
		const b = safeStageMs(publishDoneNs, processDoneNs);
		const c = safeStageMs(publishDoneNs, frameReadyNs);
		const d = safeStageMs(publishDoneNs, loopStartNs);

		if (Number.isFinite(a)) captureToProcess.push(a);
		if (Number.isFinite(b)) processToPublish.push(b);
		if (Number.isFinite(c)) captureToPublish.push(c);
		if (Number.isFinite(d)) loopTotal.push(d);

		if (published) {
			publishedCount += 1;
			if (Number.isFinite(lastPublishDoneNs)) {
				const period = safeStageMs(publishDoneNs, lastPublishDoneNs);
				if (Number.isFinite(period)) {
					publishPeriod.push(period);
				}
			}
			lastPublishDoneNs = publishDoneNs;
		}
	}

	const metrics = {
		capture_to_process_ms: summarizeMs(captureToProcess),
		process_to_publish_ms: summarizeMs(processToPublish),
		capture_to_publish_ms: summarizeMs(captureToPublish),
		loop_total_ms: summarizeMs(loopTotal),
		publish_period_ms: summarizeMs(publishPeriod),
	};

	return {
		rows_total: rows.length,
		tracked_any_rows: trackedAny,
		tracked_ratio: rows.length > 0 ? trackedAny / rows.length : 0,
		published_rows: publishedCount,
		publish_ratio: rows.length > 0 ? publishedCount / rows.length : 0,
		metrics,
	};
}

function printSummary(report) {
	const lines = [];
	lines.push("=== Teleop Latency Benchmark ===");
	lines.push(`rows_total:      ${report.rows_total}`);
	lines.push(`tracked_ratio:   ${(report.tracked_ratio * 100).toFixed(1)}%`);
	lines.push(`publish_ratio:   ${(report.publish_ratio * 100).toFixed(1)}%`);
	lines.push("");

	const sections = [
		["capture_to_process_ms", report.metrics.capture_to_process_ms],
		["process_to_publish_ms", report.metrics.process_to_publish_ms],
		["capture_to_publish_ms", report.metrics.capture_to_publish_ms],
		["publish_period_ms", report.metrics.publish_period_ms],
	];

	for (const [name, m] of sections) {
		if (!m || m.count === 0) {
			lines.push(`${name}: no valid samples`);
			continue;
		}
		lines.push(
			`${name}: count=${m.count} mean=${m.mean_ms.toFixed(2)} p50=${m.p50_ms.toFixed(2)} p95=${m.p95_ms.toFixed(2)} p99=${m.p99_ms.toFixed(2)} max=${m.max_ms.toFixed(2)} ms`,
		);
	}

	lines.push("");
	lines.push("recommendations:");
	for (const rec of report.recommendations) {
		lines.push(`- ${rec}`);
	}
	console.log(lines.join("\n"));
}

function main() {
	const args = parseArgs(process.argv.slice(2));
	const tracePath = path.resolve(args.trace);

	if (!fs.existsSync(tracePath)) {
		console.error(`Trace file not found: ${tracePath}`);
		process.exit(2);
	}

	const { rows, invalidLines } = loadTrace(tracePath);
	if (rows.length < args.minSamples) {
		console.error(
			`Not enough samples: got ${rows.length}, require at least ${args.minSamples}.`,
		);
		process.exit(3);
	}

	const base = analyze(rows);
	const report = {
		...base,
		invalid_lines: invalidLines,
		generated_at: new Date().toISOString(),
	};

	const endToEnd = report.metrics.capture_to_publish_ms;
	if (Number.isFinite(args.baselineP95) && endToEnd.count > 0) {
		report.comparison = {
			baseline_p95_ms: args.baselineP95,
			current_p95_ms: endToEnd.p95_ms,
			delta_ms: endToEnd.p95_ms - args.baselineP95,
			improved: endToEnd.p95_ms < args.baselineP95,
		};
	}

	report.recommendations = buildRecommendations(report);

	printSummary(report);

	if (args.jsonOut) {
		const outPath = path.resolve(args.jsonOut);
		fs.writeFileSync(outPath, `${JSON.stringify(report, null, 2)}\n`, "utf8");
		console.log(`\njson_report: ${outPath}`);
	}

	if (args.resultsTsv) {
		const resultsPath = path.resolve(args.resultsTsv);
		const runTag = args.runTag || new Date().toISOString().replace(/[:.]/g, "-");
		appendResultsRow(resultsPath, {
			run_tag: runTag,
			capture_to_publish_p95_ms:
				endToEnd.count > 0 ? endToEnd.p95_ms.toFixed(3) : "0.000",
			capture_to_publish_p99_ms:
				endToEnd.count > 0 ? endToEnd.p99_ms.toFixed(3) : "0.000",
			capture_to_process_p95_ms:
				report.metrics.capture_to_process_ms.count > 0
					? report.metrics.capture_to_process_ms.p95_ms.toFixed(3)
					: "0.000",
			process_to_publish_p95_ms:
				report.metrics.process_to_publish_ms.count > 0
					? report.metrics.process_to_publish_ms.p95_ms.toFixed(3)
					: "0.000",
			publish_period_p95_ms:
				report.metrics.publish_period_ms.count > 0
					? report.metrics.publish_period_ms.p95_ms.toFixed(3)
					: "0.000",
			rows_total: report.rows_total,
			status: args.status,
			description: args.description || "latency benchmark",
		});
		console.log(`results_tsv: ${resultsPath}`);
	}

	if (report.comparison) {
		const sign = report.comparison.delta_ms >= 0 ? "+" : "";
		console.log(
			`baseline_compare: current_p95=${report.comparison.current_p95_ms.toFixed(2)} ms delta=${sign}${report.comparison.delta_ms.toFixed(2)} ms improved=${report.comparison.improved}`,
		);
	}
}

main();
