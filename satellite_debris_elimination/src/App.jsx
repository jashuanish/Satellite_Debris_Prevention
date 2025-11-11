import { useState } from "react";
import * as satellite from "satellite.js";

function App() {
  const [tle, setTle] = useState("");            
  const [debrisTle, setDebrisTle] = useState(""); 
  const [output, setOutput] = useState("");

  // ------------------------------------------------------------
  // Simulate 24 hours of orbit, every 1 minute (1440 points)
  // ------------------------------------------------------------
  function simulateOrbit(satrec) {
    const positions = [];
    const velocities = [];
    const minutes = 24 * 60;
    const now = new Date();

    for (let i = 0; i < minutes; i++) {
      const time = new Date(now.getTime() + i * 60 * 1000);
      const pv = satellite.propagate(satrec, time);

      if (pv.position && pv.velocity) {
        positions.push({
          time: time.toISOString(),
          x: pv.position.x,
          y: pv.position.y,
          z: pv.position.z,
        });

        velocities.push({
          x: pv.velocity.x,
          y: pv.velocity.y,
          z: pv.velocity.z,
        });
      }
    }

    return { positions, velocities };
  }

  // ------------------------------------------------------------
  // Compute Euclidean distance between two position vectors
  // ------------------------------------------------------------
  function computeDistance(p1, p2) {
    const dx = p1.x - p2.x;
    const dy = p1.y - p2.y;
    const dz = p1.z - p2.z;
    return Math.sqrt(dx * dx + dy * dy + dz * dz);
  }

  // ------------------------------------------------------------
  // Compute risk score
  // ------------------------------------------------------------
  function computeRisk(cpaDistance, minutesUntilCpa) {
    const Rc = 2;         
    const epsilon = 1e-6; 

    const spatialRisk = Math.exp(-Math.pow(cpaDistance / Rc, 2));
    const timeRisk = 1 / (minutesUntilCpa + epsilon);

    return spatialRisk * timeRisk;
  }

  // ------------------------------------------------------------
  // RTN utilities
  // ------------------------------------------------------------
  const vecAdd = (a,b)=>({x:a.x+b.x,y:a.y+b.y,z:a.z+b.z});
  const vecSub = (a,b)=>({x:a.x-b.x,y:a.y-b.y,z:a.z-b.z});
  const vecScale=(a,s)=>({x:a.x*s,y:a.y*s,z:a.z*s});
  const dot=(a,b)=>a.x*b.x+a.y*b.y+a.z*b.z;
  const cross=(a,b)=>({
    x:a.y*b.z-a.z*b.y,
    y:a.z*b.x-a.x*b.z,
    z:a.x*b.y-a.y*b.x
  });
  const norm=(a)=>Math.sqrt(dot(a,a));
  const unit=(a)=>vecScale(a,1/(norm(a)||1));

  function computeRTN(r, v) {
    const rHat = unit(r);
    const h = cross(r, v);
    const nHat = unit(h);
    const tHat = unit(cross(nHat, rHat));
    return { rHat, tHat, nHat };
  }

  // ------------------------------------------------------------
  // Main UI
  // ------------------------------------------------------------
  return (
    <div style={{ padding: "2rem", color: "white" }}>
      <h1>Collision Avoidance Simulator (RTN Δv Enabled)</h1>

      {/* PRIMARY SATELLITE TLE INPUT */}
      <h2>Primary Satellite TLE</h2>
      <textarea
        placeholder="Paste satellite TLE here..."
        value={tle}
        onChange={(e) => setTle(e.target.value)}
        rows={3}
        style={{
          width: "100%",
          marginTop: "0.5rem",
          padding: "0.5rem",
          resize: "vertical",
        }}
      />

      {/* SECOND OBJECT / DEBRIS TLE INPUT */}
      <h2 style={{ marginTop: "2rem" }}>Debris / Second Object TLE</h2>
      <textarea
        placeholder="Paste second TLE here..."
        value={debrisTle}
        onChange={(e) => setDebrisTle(e.target.value)}
        rows={3}
        style={{
          width: "100%",
          marginTop: "0.5rem",
          padding: "0.5rem",
          resize: "vertical",
        }}
      />

      {/* Δv Inputs */}
      <h2 style={{ marginTop: "2rem" }}>RTN Δv Components (m/s)</h2>
      <div style={{ display:"flex", gap:"1rem" }}>
        <input placeholder="Radial Δv" id="dvR" type="number" style={{padding:"0.5rem"}} />
        <input placeholder="Tangential Δv" id="dvT" type="number" style={{padding:"0.5rem"}} />
        <input placeholder="Normal Δv" id="dvN" type="number" style={{padding:"0.5rem"}} />
      </div>

      <h3 style={{ marginTop:"1rem" }}>When to Apply Δv?</h3>
      <select id="dvMode" style={{padding:"0.5rem"}}>
        <option value="now">Apply Now</option>
        <option value="at_cpa">Apply at Baseline CPA</option>
        <option value="before">Minutes Before CPA</option>
      </select>

      <input
        id="dvMinutes"
        type="number"
        placeholder="Minutes Before CPA"
        style={{padding:"0.5rem", marginLeft:"1rem"}}
      />

      {/* RUN SIMULATION BUTTON */}
      <button
        style={{
          marginTop: "1.5rem",
          padding: "0.7rem 1rem",
          background: "#4CAF50",
          border: "none",
          color: "white",
          cursor: "pointer",
        }}
        onClick={() => {

          // --------------------------
          // Parse Inputs
          // --------------------------
          const dvR = parseFloat(document.getElementById("dvR").value || 0);
          const dvT = parseFloat(document.getElementById("dvT").value || 0);
          const dvN = parseFloat(document.getElementById("dvN").value || 0);
          const dvMode = document.getElementById("dvMode").value;
          const dvMinutes = parseFloat(document.getElementById("dvMinutes").value || 0);

          const satLines = tle.trim().split("\n");
          const debrisLines = debrisTle.trim().split("\n");

          if (satLines.length < 2 || debrisLines.length < 2) {
            alert("Each TLE must contain 2 lines.");
            return;
          }

          const sat1 = satellite.twoline2satrec(satLines[0], satLines[1]);
          const sat2 = satellite.twoline2satrec(debrisLines[0], debrisLines[1]);

          // --------------------------
          // Propagate both objects
          // --------------------------
          const { positions: pos1, velocities: vel1 } = simulateOrbit(sat1);
          const { positions: pos2 } = simulateOrbit(sat2);

          // --------------------------
          // Baseline CPA
          // --------------------------
          let minDist = Infinity;
          let idx = 0;

          for (let i = 0; i < pos1.length; i++) {
            const d = computeDistance(pos1[i], pos2[i]);
            if (d < minDist) {
              minDist = d;
              idx = i;
            }
          }

          const cpaTime = pos1[idx].time;
          const minutesUntilCpa = (new Date(cpaTime) - new Date()) / (1000*60);
          const baseRisk = computeRisk(minDist, minutesUntilCpa);

          // --------------------------
          // If Δv = 0 → just show baseline
          // --------------------------
          if (dvR===0 && dvT===0 && dvN===0) {
            setOutput(`
Baseline Results:
-------------------------
Closest Approach Distance: ${minDist.toFixed(3)} km
Time Until CPA: ${minutesUntilCpa.toFixed(2)} minutes
Risk Score: ${baseRisk.toExponential(4)}
`);
            return;
          }

          // --------------------------
          // Determine impulse index
          // --------------------------
          let impulseIndex = 0;

          if (dvMode === "at_cpa") impulseIndex = idx;
          if (dvMode === "before") impulseIndex = Math.max(0, idx - dvMinutes);

          // --------------------------
          // Apply RTN Δv at impulse point
          // --------------------------
          const r0 = pos1[impulseIndex];
          const v0 = vel1[impulseIndex];

          const rVec = {x:r0.x, y:r0.y, z:r0.z};
          const vVec = {x:v0.x, y:v0.y, z:v0.z};

          const { rHat, tHat, nHat } = computeRTN(rVec, vVec);

          const dvECI = vecAdd(
            vecAdd(vecScale(rHat, dvR*0.001), vecScale(tHat, dvT*0.001)),
            vecScale(nHat, dvN*0.001)
          );

          // --------------------------
          // First-order orbit modification:
          // Δr ≈ Δv * Δt
          // --------------------------
          const modified = [...pos1];

          const impulseTime = new Date(pos1[impulseIndex].time);

          for (let i = impulseIndex; i < modified.length; i++) {
            const t = new Date(modified[i].time);
            const dt = (t - impulseTime) / 1000; // seconds
            const dr = vecScale(dvECI, dt);
            modified[i] = vecAdd(modified[i], dr);
          }

          // --------------------------
          // Recompute CPA after Δv
          // --------------------------
          let newMin = Infinity;
          let newIdx = 0;

          for (let i = 0; i < modified.length; i++) {
            const d = computeDistance(modified[i], pos2[i]);
            if (d < newMin) {
              newMin = d;
              newIdx = i;
            }
          }

          const newCPA = pos1[newIdx].time;
          const newMinutes = (new Date(newCPA) - new Date()) / (1000*60);
          const newRisk = computeRisk(newMin, newMinutes);

          // --------------------------
          // Output
          // --------------------------
          setOutput(`
RTN Δv Applied:
-------------------------
Δv_R = ${dvR} m/s
Δv_T = ${dvT} m/s
Δv_N = ${dvN} m/s
Applied At Index: ${impulseIndex}

Baseline CPA:
  Distance: ${minDist.toFixed(3)} km
  Time Until CPA: ${minutesUntilCpa.toFixed(2)} min
  Risk Score: ${baseRisk.toExponential(4)}

Post-Δv CPA:
  Distance: ${newMin.toFixed(3)} km
  Time Until CPA: ${newMinutes.toFixed(2)} min
  Risk Score: ${newRisk.toExponential(4)}

`);
        }}
      >
        Run Simulation With RTN Δv
      </button>

      {/* OUTPUT SECTION */}
      <div style={{ marginTop: "2rem" }}>
        <h2>Simulation Output</h2>
        <pre style={{ whiteSpace: "pre-wrap", marginTop: "1rem" }}>
          {output || "No results yet."}
        </pre>
      </div>
    </div>
  );
}

export default App;
