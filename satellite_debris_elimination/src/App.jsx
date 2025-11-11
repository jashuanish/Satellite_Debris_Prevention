// App.jsx
// LEO Collision Avoidance demo with:
// - 24h SGP4 propagation (satellite.js)
// - Closest Point of Approach (CPA) + simple risk score
// - RTN Δv engine (apply small R/T/N impulses and re-check CPA)
// - Two-body (Cowell) post-impulse propagation

import { useState } from "react";
import * as satellite from "satellite.js";

// -------- math helpers --------
const MU = 398600.4418; // km^3/s^2
const DT = 60;          // seconds per integration step (1 min)

function norm(v) { return Math.hypot(v.x, v.y, v.z); }
function add(a,b){ return {x:a.x+b.x, y:a.y+b.y, z:a.z+b.z}; }
function sub(a,b){ return {x:a.x-b.x, y:a.y-b.y, z:a.z-b.z}; }
function scale(a,s){ return {x:a.x*s, y:a.y*s, z:a.z*s}; }
function cross(a,b){ return { x:a.y*b.z-a.z*b.y, y:a.z*b.x-a.x*b.z, z:a.x*b.y-a.y*b.x }; }
function unit(a){ const n = norm(a); return scale(a, 1/n); }
function distance(p1,p2){ return norm(sub(p1,p2)); }

function accelGravity(r){
  const rmag = norm(r);
  return scale(r, -MU/(rmag*rmag*rmag));
}

// simple velocity–Verlet two-body propagator
function propagateCowell(r0, v0, steps, dt){
  const out = [];
  let r = {...r0}, v = {...v0};
  for(let i=0;i<steps;i++){
    const a  = accelGravity(r);
    const r1 = add(r, add(scale(v,dt), scale(a,0.5*dt*dt)));
    const a1 = accelGravity(r1);
    const v1 = add(v, scale(add(a,a1), 0.5*dt));
    r = r1; v = v1;
    out.push({ r:{...r}, v:{...v} });
  }
  return out;
}

function rtnBasis(r, v){
  const Rhat = unit(r);
  const h    = cross(r, v);
  const Nhat = unit(h);
  const That = unit(cross(Nhat, Rhat));
  return { Rhat, That, Nhat };
}

function computeRisk(cpaKm, minutesUntil){
  const Rc = 5;        // safety radius (km)
  const eps = 1e-6;
  const spatial = Math.exp(-Math.pow(cpaKm/Rc, 2));
  const temporal = 1/(Math.max(minutesUntil,0)+eps);
  return spatial*temporal;
}

export default function App(){
  // inputs
  const [tle, setTle] = useState("");
  const [debrisTle, setDebrisTle] = useState("");

  // output text
  const [output, setOutput] = useState("");

  // stored baseline tracks
  const [pos1, setPos1] = useState([]);  // [{time,x,y,z}]
  const [vel1, setVel1] = useState([]);  // [{vx,vy,vz}]
  const [pos2, setPos2] = useState([]);

  // CPA snapshot
  const [closestIndex, setClosestIndex] = useState(0);
  const [closestTime, setClosestTime]   = useState("");
  const [minDist, setMinDist]           = useState(Infinity);

  // RTN Δv controls
  const [dvr, setDvr] = useState(0);   // m/s
  const [dvt, setDvt] = useState(0);   // m/s
  const [dvn, setDvn] = useState(0);   // m/s
  const [applyIndex, setApplyIndex] = useState(0); // minute index (0..1439)

  // ---- SGP4 propagation for 24h (1-min step) ----
  function simulateOrbit(satrec){
    const minutes = 24*60;
    const now = new Date();
    const positions = [];
    const velocities = [];
    for(let i=0;i<minutes;i++){
      const t = new Date(now.getTime() + i*60000);
      const pv = satellite.propagate(satrec, t);
      if(pv.position && pv.velocity){
        positions.push({ time:t.toISOString(), x:pv.position.x, y:pv.position.y, z:pv.position.z });
        velocities.push({ vx:pv.velocity.x, vy:pv.velocity.y, vz:pv.velocity.z });
      }
    }
    return { positions, velocities };
  }

  function findCPA(p1, p2){
    let idx = 0, dmin = Infinity;
    const N = Math.min(p1.length, p2.length);
    for(let i=0;i<N;i++){
      const d = distance(p1[i], p2[i]);
      if(d < dmin){ dmin = d; idx = i; }
    }
    return { idx, dmin };
  }

  // ---- baseline run ----
  function runSimulation(){
    const satLines    = tle.trim().split("\n");
    const debrisLines = debrisTle.trim().split("\n");

    if(satLines.length<2 || debrisLines.length<2){ alert("Each TLE needs 2 lines."); return; }
    if(!satLines[0].startsWith("1") || !satLines[1].startsWith("2")){ alert("Primary TLE invalid."); return; }
    if(!debrisLines[0].startsWith("1") || !debrisLines[1].startsWith("2")){ alert("Debris TLE invalid."); return; }

    const sat1 = satellite.twoline2satrec(satLines[0], satLines[1]);
    const sat2 = satellite.twoline2satrec(debrisLines[0], debrisLines[1]);

    const { positions:p1, velocities:v1 } = simulateOrbit(sat1);
    const { positions:p2 }               = simulateOrbit(sat2);

    const { idx, dmin } = findCPA(p1, p2);

    const now = new Date();
    const cpaTime = new Date(p1[idx].time);
    const minutesUntil = (cpaTime - now)/60000;
    const risk = computeRisk(dmin, minutesUntil);

    // store for maneuver stage
    setPos1(p1); setVel1(v1); setPos2(p2);
    setClosestIndex(idx); setClosestTime(p1[idx].time); setMinDist(dmin);
    setApplyIndex(idx); // default to apply near CPA

    setOutput(
`Collision Check Complete!
-------------------------

Closest approach:
  Time: ${p1[idx].time}
  Distance: ${dmin.toFixed(3)} km
  Time until CPA: ${minutesUntil.toFixed(2)} minutes
  Risk score: ${risk.toExponential(4)}`
    );
  }

  // ---- apply RTN Δv and recompute CPA ----
  function applyRtnDeltaV(){
    if(!pos1.length || !pos2.length){ alert("Run the simulation first."); return; }

    const idx = Math.max(0, Math.min(applyIndex|0, pos1.length-2));
    const r0 = { x:pos1[idx].x, y:pos1[idx].y, z:pos1[idx].z };
    const v0 = { x:vel1[idx].vx, y:vel1[idx].vy, z:vel1[idx].vz };

    const { Rhat, That, Nhat } = rtnBasis(r0, v0);
    // convert m/s -> km/s
    const dV = add(add(scale(Rhat, dvr/1000), scale(That, dvt/1000)), scale(Nhat, dvn/1000));
    const v0p = add(v0, dV);

    // propagate from the impulse forward
    const steps = pos1.length - (idx+1);
    const traj = propagateCowell(r0, v0p, steps, DT);

    // build the post-maneuver track by stitching
    const p1Post = pos1.map((p, i) => {
      if(i <= idx) return {...p};
      const k = i - (idx+1);
      return { time: pos1[i].time, x: traj[k].r.x, y: traj[k].r.y, z: traj[k].r.z };
    });

    // new CPA
    const { idx: idxPost, dmin: dminPost } = findCPA(p1Post, pos2);

    const now = new Date();
    const tPost = new Date(p1Post[idxPost].time);
    const minutesUntilPost = (tPost - now)/60000;
    const riskPost = computeRisk(dminPost, minutesUntilPost);

    // baseline risk for comparison
    const baselineRisk = (() => {
      const t0 = new Date(closestTime);
      return computeRisk(minDist, (t0 - now)/60000);
    })();

    setOutput(
`RTN Δv Applied:
-------------------------
Δv_R = ${dvr} m/s
Δv_T = ${dvt} m/s
Δv_N = ${dvn} m/s
Applied At Minute Index: ${idx}

Baseline CPA:
  Distance: ${minDist.toFixed(3)} km
  Risk: ${baselineRisk.toExponential(4)}

Post-Δv CPA:
  Distance: ${dminPost.toFixed(3)} km
  Risk: ${riskPost.toExponential(4)}
  Time: ${p1Post[idxPost].time}`
    );
  }

  // -------- UI --------
  return (
    <div style={{padding:"1.5rem", color:"#fff", fontFamily:"system-ui, -apple-system, Segoe UI, Roboto"}}>
      <h1>LEO Collision Avoidance Simulator</h1>

      <h2>Primary TLE</h2>
      <textarea
        value={tle}
        onChange={(e)=>setTle(e.target.value)}
        rows={3}
        style={{width:"100%", padding:10}}
      ></textarea>

      <h2>Debris TLE</h2>
      <textarea
        value={debrisTle}
        onChange={(e)=>setDebrisTle(e.target.value)}
        rows={3}
        style={{width:"100%", padding:10}}
      ></textarea>

      <button
        onClick={runSimulation}
        style={{marginTop:12, padding:"10px 14px", background:"#16a34a", border:"none", color:"#fff", borderRadius:6, cursor:"pointer"}}
      >
        Run Simulation
      </button>

      <hr style={{margin:"20px 0", borderColor:"#333"}} />

      <h2>RTN Δv Engine</h2>
      <div style={{display:"grid", gridTemplateColumns:"repeat(4, minmax(0,1fr))", gap:12, maxWidth:900}}>
        <label style={{display:"grid"}}>
          <span>Δv_R (m/s)</span>
          <input type="number" value={dvr} onChange={(e)=>setDvr(parseFloat(e.target.value||"0"))}
            style={{padding:8, background:"#111", color:"#fff", border:"1px solid #333", borderRadius:6}}/>
        </label>
        <label style={{display:"grid"}}>
          <span>Δv_T (m/s)</span>
          <input type="number" value={dvt} onChange={(e)=>setDvt(parseFloat(e.target.value||"0"))}
            style={{padding:8, background:"#111", color:"#fff", border:"1px solid #333", borderRadius:6}}/>
        </label>
        <label style={{display:"grid"}}>
          <span>Δv_N (m/s)</span>
          <input type="number" value={dvn} onChange={(e)=>setDvn(parseFloat(e.target.value||"0"))}
            style={{padding:8, background:"#111", color:"#fff", border:"1px solid #333", borderRadius:6}}/>
        </label>
        <label style={{display:"grid"}}>
          <span>Apply at minute (0–1439)</span>
          <input type="number" value={applyIndex} onChange={(e)=>setApplyIndex(parseInt(e.target.value||"0",10))}
            style={{padding:8, background:"#111", color:"#fff", border:"1px solid #333", borderRadius:6}}/>
        </label>
      </div>

      <button
        onClick={applyRtnDeltaV}
        style={{marginTop:12, padding:"10px 14px", background:"#2563eb", border:"none", color:"#fff", borderRadius:6, cursor:"pointer"}}
      >
        Apply RTN Δv &amp; Recompute CPA
      </button>

      <p style={{fontSize:12, color:"#aaa", marginTop:8}}>
        Tip: try a tiny along-track Δv (e.g., +0.05 to +0.2 m/s) near the risky minute index.
      </p>

      <h2>Output</h2>
      <pre style={{whiteSpace:"pre-wrap", background:"#0b0b0b", padding:12, border:"1px solid #222", borderRadius:8}}>
{output || "No results yet."}
      </pre>
    </div>
  );
}
