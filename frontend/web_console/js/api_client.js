// REST and WebSocket transport client for C++20 Swarm Server with GitHub Pages static replay fallback

const SwarmAPI = {
    _staticModePromise: null,
    _scenarioCache: new Map(),
    _ablationCache: null,
    _replayState: {
        frames: [],
        idx: 0,
        paused: false,
        timer: null,
        onFrame: null,
        onStatus: null,
        seenFrames: [],
    },

    async isStaticMode() {
        if (this._staticModePromise) return this._staticModePromise;
        this._staticModePromise = (async () => {
            const host = window.location.hostname;
            if (window.location.protocol === "file:" || host.endsWith("github.io")) {
                return true;
            }
            try {
                const ctrl = new AbortController();
                const tid = setTimeout(() => ctrl.abort(), 700);
                const res = await fetch("/api/v1/health", { signal: ctrl.signal });
                clearTimeout(tid);
                return !res.ok;
            } catch (_) {
                return true;
            }
        })();
        return this._staticModePromise;
    },

    getToken() {
        const el = document.getElementById("inp-token");
        return el ? el.value.trim() : "";
    },

    headers() {
        const h = { "Content-Type": "application/json" };
        const tok = this.getToken();
        if (tok) h["X-Swarm-Token"] = tok;
        return h;
    },

    async _loadScenario(name) {
        if (this._scenarioCache.has(name)) {
            return this._scenarioCache.get(name);
        }
        const res = await fetch(`static_data/${name}.json`);
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        const data = await res.json();
        const frames = data.frames || [];
        this._scenarioCache.set(name, frames);
        return frames;
    },

    async _switchStaticScenario(name) {
        const frames = await this._loadScenario(name);
        this._replayState.frames = frames;
        this._replayState.idx = 0;
        this._replayState.paused = false;
        this._replayState.seenFrames = [];
        if (typeof SwarmPlots !== "undefined") {
            SwarmPlots.history = { t: [], maxXte: [], maxSig3: [] };
        }
        if (frames.length > 0 && this._replayState.onFrame) {
            this._replayState.seenFrames.push(frames[0]);
            this._replayState.onFrame(frames[0]);
            this._replayState.idx = 1;
        }
    },

    async inject(payload) {
        if (await this.isStaticMode()) {
            const st = this._replayState;
            if (payload.action === "pause") {
                st.paused = Boolean(payload.flag);
                return { status: "applied", action: "pause" };
            }
            let scenario = "nominal";
            if (payload.action === "preset") {
                scenario = payload.text === "reset" ? "nominal" : payload.text;
            } else if (payload.action === "rotate_master") {
                scenario = "rotate_master";
            } else if (payload.action === "formation") {
                const f = Number(payload.val1) || 0;
                scenario = f === 0 ? "nominal" : `formation_${f}`;
            } else if (payload.action === "reset") {
                scenario = "nominal";
            }
            await this._switchStaticScenario(scenario);
            return { status: "applied", action: payload.action, scenario };
        }
        const res = await fetch("/api/v1/inject", {
            method: "POST",
            headers: this.headers(),
            body: JSON.stringify(payload),
        });
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        return res.json();
    },

    async runAblation() {
        if (await this.isStaticMode()) {
            if (!this._ablationCache) {
                const res = await fetch("static_data/ablation.json");
                if (!res.ok) throw new Error(`HTTP ${res.status}`);
                this._ablationCache = await res.json();
            }
            return this._ablationCache;
        }
        const res = await fetch("/api/v1/ablation", {
            method: "POST",
            headers: this.headers(),
            body: "{}",
        });
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        return res.json();
    },

    exportStaticCsv() {
        const frames = this._replayState.seenFrames.length
            ? this._replayState.seenFrames
            : this._replayState.frames.slice(0, 1);
        const rows = ["sim_time_s,uav_id,alive,is_master,dr_active,true_n,true_e,alt_m,xte_m,pos_sigma3,soc,v_term,mode"];
        for (const f of frames) {
            for (const u of f.uavs || []) {
                rows.push([
                    f.sim_time_s,
                    u.id,
                    u.alive ? 1 : 0,
                    u.is_master ? 1 : 0,
                    u.dr_active ? 1 : 0,
                    u.true_pos[0],
                    u.true_pos[1],
                    u.true_pos[2],
                    u.xte_m,
                    u.pos_sigma3,
                    u.soc,
                    u.v_term,
                    u.mode,
                ].join(","));
            }
        }
        const blob = new Blob([rows.join("\n") + "\n"], { type: "text/csv;charset=utf-8" });
        const url = URL.createObjectURL(blob);
        const a = document.createElement("a");
        a.href = url;
        a.download = "swarm_telemetry.csv";
        document.body.appendChild(a);
        a.click();
        a.remove();
        URL.revokeObjectURL(url);
    },

    async connectSocket(onFrame, onStatus) {
        if (await this.isStaticMode()) {
            const st = this._replayState;
            if (st.timer) clearInterval(st.timer);
            st.onFrame = onFrame;
            st.onStatus = onStatus;
            onStatus("STATIC_REPLAY");
            await this._switchStaticScenario("nominal");
            st.timer = setInterval(() => {
                if (st.paused || st.frames.length === 0) return;
                if (st.idx >= st.frames.length) {
                    st.idx = 0;
                    st.seenFrames = [];
                    if (typeof SwarmPlots !== "undefined") {
                        SwarmPlots.history = { t: [], maxXte: [], maxSig3: [] };
                    }
                }
                const frame = st.frames[st.idx++];
                st.seenFrames.push(frame);
                onFrame(frame);
            }, 320);
            return {
                close() {
                    if (st.timer) {
                        clearInterval(st.timer);
                        st.timer = null;
                    }
                },
            };
        }
        const proto = window.location.protocol === "https:" ? "wss" : "ws";
        const tok = this.getToken();
        const q = tok ? `?token=${encodeURIComponent(tok)}` : "";
        const ws = new WebSocket(`${proto}://${window.location.host}/ws/swarm${q}`);
        ws.onopen = () => onStatus("CONNECTED");
        ws.onclose = () => onStatus("RECONNECTING");
        ws.onmessage = (evt) => {
            try { onFrame(JSON.parse(evt.data)); } catch (_) {}
        };
        return ws;
    },
};
