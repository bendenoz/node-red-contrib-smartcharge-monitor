"use strict";

const fs = require("fs");
const path = require("path");

const htmlPath = path.join(__dirname, "monitor.html");
const html = fs.readFileSync(htmlPath, "utf8");

function extractScriptBlock(source) {
  const match = source.match(
    /<script\s+type="text\/javascript">([\s\S]*?)<\/script>/
  );
  if (!match) {
    throw new Error("Could not find <script type=\"text/javascript\"> block");
  }
  return match[1];
}

function createMockJQuery(initialElements = {}) {
  const store = new Map();

  function ensureRecord(selector) {
    if (!store.has(selector)) {
      store.set(selector, {
        present: false,
        val: "",
        visible: false,
        text: "",
        attrs: {},
        handlers: {},
      });
    }
    return store.get(selector);
  }

  Object.entries(initialElements).forEach(([selector, init]) => {
    const rec = ensureRecord(selector);
    rec.present = init.present !== undefined ? init.present : true;
    if (init.val !== undefined) rec.val = init.val;
    if (init.visible !== undefined) rec.visible = init.visible;
    if (init.text !== undefined) rec.text = init.text;
    if (init.attrs) rec.attrs = { ...init.attrs };
  });

  function wrap(rec) {
    const api = {
      get length() {
        return rec.present ? 1 : 0;
      },
      val(next) {
        if (arguments.length === 0) return rec.val;
        rec.val = next;
        return api;
      },
      show() {
        rec.visible = true;
        return api;
      },
      hide() {
        rec.visible = false;
        return api;
      },
      toggle() {
        rec.visible = !rec.visible;
        return api;
      },
      is(query) {
        if (query === ":visible") return Boolean(rec.visible);
        return false;
      },
      text(next) {
        if (arguments.length === 0) return rec.text;
        rec.text = next;
        return api;
      },
      attr(name, value) {
        if (arguments.length === 1) return rec.attrs[name];
        if (value === undefined || value === null || value === false) {
          delete rec.attrs[name];
        } else {
          rec.attrs[name] = value;
        }
        return api;
      },
      on(events, handler) {
        events
          .split(/\s+/)
          .filter(Boolean)
          .forEach((evt) => {
            if (!rec.handlers[evt]) rec.handlers[evt] = [];
            rec.handlers[evt].push(handler);
          });
        return api;
      },
      trigger(evt) {
        const list = rec.handlers[evt] || [];
        list.forEach((fn) => fn.call(rec));
        return api;
      },
    };
    return api;
  }

  const $ = (selectorOrEl) => {
    if (typeof selectorOrEl === "string") {
      return wrap(ensureRecord(selectorOrEl));
    }
    if (selectorOrEl && typeof selectorOrEl === "object") {
      return wrap(selectorOrEl);
    }
    return wrap({
      present: false,
      val: "",
      visible: false,
      text: "",
      attrs: {},
      handlers: {},
    });
  };

  $._store = store;
  return $;
}

function loadNodeDef(initialElements) {
  let registeredName = null;
  let nodeDef = null;
  const RED = {
    nodes: {
      registerType: (name, def) => {
        registeredName = name;
        nodeDef = def;
      },
    },
  };
  const $ = createMockJQuery(initialElements);
  const script = extractScriptBlock(html);
  new Function("RED", "$", script)(RED, $);
  return { registeredName, nodeDef, $ };
}

function standardEditorElements(overrides = {}) {
  return {
    "#node-input-cutoff": { val: "" },
    "#node-input-chargerEfficiency": { val: "" },
    "#node-input-peakCharge": { val: "" },
    "#node-input-pwrStdev": { val: "" },
    "#smartcharge-advanced-settings": { visible: false },
    "#btn-smartcharge-toggle-advanced-settings": {
      text: "Show Advanced Settings",
      attrs: { "aria-expanded": "false" },
    },
    ...overrides,
  };
}

describe("monitor/monitor.html", () => {
  it("contains expected template and help markup", () => {
    expect(html).toContain('id="node-input-cutoff"');
    expect(html).toContain('id="node-input-name"');
    expect(html).toContain('id="node-input-chargerEfficiency"');
    expect(html).toContain('id="node-input-peakCharge"');
    expect(html).toContain('id="node-input-pwrStdev"');
    expect(html).toContain('aria-expanded="false"');
    expect(html).toContain('aria-controls="smartcharge-advanced-settings"');
    expect(html).toContain('class="form-tips"');
    expect(html).toContain("Target charge (%)");
    expect(html).toContain("Peak Charge (%)");
    expect(html).toContain("Power Uncertainty (W)");

    const helpMatch = html.match(
      /<script\s+type="text\/html"\s+data-help-name="smartcharge-monitor">([\s\S]*?)<\/script>/
    );
    expect(helpMatch).not.toBeNull();
    const help = helpMatch[1];
    expect(help).toContain("Watts (<code>&gt;= 0</code>)");
    expect(help).toContain("Sending <code>0</code>");
    expect(help).toContain("signals Stop");
    expect(help).toContain('Always <code>"value"</code>.');
    expect(help).toContain('Always <code>"rate"</code>.');
    expect(help).toContain("<h3>Configuration</h3>");
    expect(help).toContain("Target charge (%)");
    expect(help).toContain("Charger Efficiency");
    expect(help).toContain("Peak Charge (%)");
    expect(help).toContain("Power Uncertainty (W)");
  });

  it("isolates cross-node validation from another open node's DOM fields", () => {
    const { registeredName, nodeDef, $ } = loadNodeDef(
      standardEditorElements({
        "#node-input-cutoff": { val: "84" },
        "#node-input-peakCharge": { val: "85" },
      })
    );
    expect(registeredName).toBe("smartcharge-monitor");

    const nodeA = { id: "node-a", cutoff: "84", peakCharge: "85" };
    const nodeB = { id: "node-b", cutoff: "83", peakCharge: "80" };

    nodeDef.oneditprepare.call(nodeA);

    // Node A reads live DOM (peakCharge 85 -> cutoff 84 is invalid)
    expect(nodeDef.defaults.cutoff.validate.call(nodeA, "84")).toBe(false);
    // Node B must read its own properties (peakCharge 80 -> cutoff 83 is valid)
    expect(nodeDef.defaults.cutoff.validate.call(nodeB, "83")).toBe(true);
    // Mutating DOM while Node A is open must not affect Node B's peakCharge validation
    $("#node-input-cutoff").val("75");
    expect(nodeDef.defaults.peakCharge.validate.call(nodeB, "80")).toBe(true);
    expect(nodeDef.defaults.peakCharge.validate.call(nodeA, "80")).toBe(false);
  });

  it("backfills legacy blank defaults and adapts blank cutoff to peakCharge", () => {
    // Legacy node with cutoff set and blank advanced fields
    const leg = loadNodeDef(
      standardEditorElements({
        "#node-input-cutoff": { val: "83" },
      })
    );
    leg.nodeDef.oneditprepare.call({ id: "leg", cutoff: "83" });
    expect(leg.$("#node-input-cutoff").val()).toBe("83");
    expect(leg.$("#node-input-chargerEfficiency").val()).toBe("0.72");
    expect(leg.$("#node-input-peakCharge").val()).toBe("80");
    expect(leg.$("#node-input-pwrStdev").val()).toBe("0.15");
    expect(leg.$("#smartcharge-advanced-settings").is(":visible")).toBe(false);
    expect(
      leg.$("#btn-smartcharge-toggle-advanced-settings").attr("aria-expanded")
    ).toBe("false");

    // High peakCharge 90 with blank cutoff -> max(85, min(100, 95)) = 95
    const hi = loadNodeDef(
      standardEditorElements({
        "#node-input-cutoff": { val: "" },
        "#node-input-peakCharge": { val: "90" },
      })
    );
    hi.nodeDef.oneditprepare.call({ id: "hi", cutoff: "", peakCharge: "90" });
    expect(hi.$("#node-input-cutoff").val()).toBe("95");

    // Very high peakCharge 98 with blank cutoff -> clamped to 100
    const vhi = loadNodeDef(
      standardEditorElements({
        "#node-input-cutoff": { val: "" },
        "#node-input-peakCharge": { val: "98" },
      })
    );
    vhi.nodeDef.oneditprepare.call({ id: "vhi", cutoff: "", peakCharge: "98" });
    expect(vhi.$("#node-input-cutoff").val()).toBe("100");
  });

  it("exempts blank and out-of-range cutoff values when validating peakCharge", () => {
    const { nodeDef } = loadNodeDef(standardEditorElements());

    for (const cutoff of ["0", "-5", "105", "", "abc"]) {
      expect(
        nodeDef.defaults.peakCharge.validate.call(
          { id: "n1", cutoff },
          "80"
        )
      ).toBe(true);
    }
    expect(
      nodeDef.defaults.peakCharge.validate.call({ id: "n1", cutoff: "80" }, "80")
    ).toBe(false);
    expect(
      nodeDef.defaults.peakCharge.validate.call({ id: "n1", cutoff: "75" }, "80")
    ).toBe(false);
  });

  it("auto-expands advanced settings when a hidden field is invalid and toggles ARIA state", () => {
    const { nodeDef, $ } = loadNodeDef(
      standardEditorElements({
        "#node-input-cutoff": { val: "85" },
        "#node-input-chargerEfficiency": { val: "72" },
        "#node-input-peakCharge": { val: "80" },
        "#node-input-pwrStdev": { val: "0.15" },
      })
    );
    nodeDef.oneditprepare.call({
      id: "bad-adv",
      cutoff: "85",
      chargerEfficiency: "72",
      peakCharge: "80",
      pwrStdev: "0.15",
    });

    const section = $("#smartcharge-advanced-settings");
    const btn = $("#btn-smartcharge-toggle-advanced-settings");
    expect(section.is(":visible")).toBe(true);
    expect(btn.text()).toBe("Hide Advanced Settings");
    expect(btn.attr("aria-expanded")).toBe("true");

    btn.trigger("click");
    expect(section.is(":visible")).toBe(false);
    expect(btn.text()).toBe("Show Advanced Settings");
    expect(btn.attr("aria-expanded")).toBe("false");

    btn.trigger("click");
    expect(section.is(":visible")).toBe(true);
    expect(btn.text()).toBe("Hide Advanced Settings");
    expect(btn.attr("aria-expanded")).toBe("true");
  });

  it("rejects invalid non-blank inputs across all four fields", () => {
    const { nodeDef } = loadNodeDef(standardEditorElements());
    const node = { id: "n1", cutoff: "85", peakCharge: "80" };

    // cutoff: must be > peakCharge (80) and <= 100
    for (const bad of ["abc", true, false, "0", "-5", "80", "100.1", "Infinity"]) {
      expect(nodeDef.defaults.cutoff.validate.call(node, bad)).toBe(false);
    }
    expect(nodeDef.defaults.cutoff.validate.call(node, "")).toBe(true);
    expect(nodeDef.defaults.cutoff.validate.call(node, "85")).toBe(true);
    expect(nodeDef.defaults.cutoff.validate.call(node, "100")).toBe(true);

    // chargerEfficiency: (0, 1]
    for (const bad of ["abc", true, false, "0", "-0.5", "1.01", "72", "NaN"]) {
      expect(nodeDef.defaults.chargerEfficiency.validate.call(node, bad)).toBe(
        false
      );
    }
    expect(nodeDef.defaults.chargerEfficiency.validate.call(node, "")).toBe(true);
    expect(nodeDef.defaults.chargerEfficiency.validate.call(node, "1")).toBe(true);
    expect(nodeDef.defaults.chargerEfficiency.validate.call(node, "0.72")).toBe(
      true
    );

    // peakCharge: [0, 100) and < cutoff (85)
    for (const bad of ["abc", true, false, "-1", "85", "100", "105"]) {
      expect(nodeDef.defaults.peakCharge.validate.call(node, bad)).toBe(false);
    }
    expect(nodeDef.defaults.peakCharge.validate.call(node, "")).toBe(true);
    expect(nodeDef.defaults.peakCharge.validate.call(node, "0")).toBe(true);
    expect(nodeDef.defaults.peakCharge.validate.call(node, "80")).toBe(true);

    // pwrStdev: (0, 1e6]
    for (const bad of ["abc", true, false, "0", "-0.1", "1000000.1", "Infinity"]) {
      expect(nodeDef.defaults.pwrStdev.validate.call(node, bad)).toBe(false);
    }
    expect(nodeDef.defaults.pwrStdev.validate.call(node, "")).toBe(true);
    expect(nodeDef.defaults.pwrStdev.validate.call(node, "0.15")).toBe(true);
    expect(nodeDef.defaults.pwrStdev.validate.call(node, "1000000")).toBe(true);
  });

  it("respects skipValidation on input cross-triggers and clears editingNodeId on close hooks", () => {
    const { nodeDef, $ } = loadNodeDef(
      standardEditorElements({
        "#node-input-cutoff": { val: "85" },
        "#node-input-peakCharge": { val: "80" },
      })
    );
    const node = { id: "node-a", cutoff: "85", peakCharge: "80" };
    const cutoffEl = $("#node-input-cutoff");
    const peakEl = $("#node-input-peakCharge");
    const cutoffChange = jest.fn();
    const peakChange = jest.fn();
    cutoffEl.on("change", cutoffChange);
    peakEl.on("change", peakChange);

    nodeDef.oneditprepare.call(node);

    cutoffEl.trigger("input");
    expect(peakChange).toHaveBeenCalledTimes(1);
    cutoffEl.attr("skipValidation", "true");
    cutoffEl.trigger("input");
    expect(peakChange).toHaveBeenCalledTimes(1);
    cutoffEl.attr("skipValidation", undefined);

    peakEl.trigger("input");
    expect(cutoffChange).toHaveBeenCalledTimes(1);
    peakEl.attr("skipValidation", "true");
    peakEl.trigger("input");
    expect(cutoffChange).toHaveBeenCalledTimes(1);

    // Verify oneditsave, oneditcancel, and oneditdelete each clear editingNodeId
    for (const hook of ["oneditsave", "oneditcancel", "oneditdelete"]) {
      peakEl.val("95");
      nodeDef.oneditprepare.call(node);
      // While editing node-a, validate reads live DOM (peakCharge 95 -> cutoff 85 is false)
      expect(nodeDef.defaults.cutoff.validate.call(node, "85")).toBe(false);
      nodeDef[hook].call(node);
      // After hook clears editingNodeId, validate falls back to node properties (peakCharge 80 -> true)
      expect(nodeDef.defaults.cutoff.validate.call(node, "85")).toBe(true);
    }
  });
});
