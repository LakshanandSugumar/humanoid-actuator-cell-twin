// Records the demo video: drives the HMI in a headless browser while the twin
// runs in real time. Needs the runner and the HMI server started first:
//
//   python -m cell.runner --fresh-db --warmup 240 &
//   python -m hmi.server &
//   node tools/record_demo.js ../media/demo_raw          (webm in that folder)
//
// Every action goes through the HMI or the test-bench panel, as a person would.
const { chromium } = require('playwright');

const URL = process.env.HMI || 'http://127.0.0.1:8080';
const out = process.argv[2] || 'demo_raw';
const sleep = ms => new Promise(r => setTimeout(r, ms));

(async () => {
  const browser = await chromium.launch();
  const ctx = await browser.newContext({ viewport: { width: 1600, height: 960 }, recordVideo: { dir: out, size: { width: 1600, height: 960 } } });
  const page = await ctx.newPage();
  const t0 = Date.now();
  const log = (...a) => console.log(((Date.now() - t0) / 1000).toFixed(1).padStart(6), ...a);
  const sim = c => page.evaluate(c => fetch('/cmd/sim', { method: 'POST', body: JSON.stringify(c) }), c);
  const caption = t => sim({ type: 'caption', text: t });
  const state = () => page.evaluate(() => fetch('/state').then(r => r.json()));
  const tab = t => page.click(`#tabs button[data-t=${t}]`);
  async function waitFor(pred, ms, step = 250) {
    const end = Date.now() + ms;
    while (Date.now() < end) { const s = await state(); if (pred(s)) return s; await sleep(step); }
    return null;
  }

  await page.goto(URL);
  await page.selectOption('#fault', 'robot_drop');
  await sleep(1500);

  // ---------------------------------------------------------------- 1. a normal cycle
  log('intro');
  await caption('Virtual commissioning: the IEC 61131-3 PLC program runs scan by scan against a simulation of the cell, over OPC UA');
  await sleep(7000);
  await caption('Rotary dial, 6 stations: robot load + DMC read, force-guided insertion and press-fit, vision, cover + 6 screws, end-of-line motor test, unload');
  await sleep(8000);
  await tab('press');
  await caption('P2: the robot press-fits bearing and seal with its force/torque sensor; the force-displacement curve must hit the window');
  await sleep(8000);
  await tab('vision');
  await caption('P3: the camera measures bearing and seal position (circle fits on the image): pass/fail plus offset in mm');
  await sleep(7000);
  await tab('screw');
  await caption('P4: six screws in a star pattern, each monitored on torque and angle, stored per serial');
  await sleep(7000);
  await tab('eol');
  await caption('P5: end-of-line test runs the actuator through a motion profile: torque ripple, backlash, current, winding temperature');
  await sleep(8000);

  // seed a quality defect now so it reaches the vision station later
  await sim({ type: 'inject', fault: 'next_seal_inverted', value: true });

  // ---------------------------------------------------------------- 2. collaborative safety
  log('walk in');
  await caption('Safety: a person walks up to the robot. Laser scanner warning field -> safely limited speed (250 mm/s)');
  await page.click('text=Person walks to the robot');
  await waitFor(s => s.Safety_RobotPaused, 12000);
  await caption('Protective field: protective stop (SS2). The cell keeps running; the robot restarts by itself once the person has left');
  await waitFor(s => !s.Safety_RobotPaused, 20000);
  await sleep(2500);

  // ---------------------------------------------------------------- 3. equipment fault
  log('fault');
  await page.selectOption('#fault', 'vacuum_leak');
  await caption('Fault injection: the cover gripper loses vacuum. Watch the PLC detect it...');
  await page.click('text=Inject');
  const ab = await waitFor(s => s.StateText === 'ABORTED', 40000);
  log('aborted', ab && ab.ActiveFaultCode);
  await caption('...the cover placer step chain sees the vacuum drop, raises alarm 402 and stops the cell in a defined state (first-out fault shown)');
  await sleep(9000);
  await caption('Maintenance fixes the gripper, then Fault reset and Start: the step chain retries the cover from the magazine, no part is lost');
  await page.click('text=Clear');
  await sleep(2500);
  await page.click('text=Fault reset');
  await sleep(1500);
  await page.click('text=Acknowledge');
  await sleep(1000);
  await page.click('button:has-text("Start")');
  await waitFor(s => s.StateText === 'EXECUTE', 8000);
  await sleep(6000);

  // ---------------------------------------------------------------- 4. reject, rework, traceability
  log('wait NOK');
  await tab('vision');
  await caption('Quality: a part with an inverted seal was loaded earlier. The vision check will catch it at P3');
  const nok = await waitFor(s => (s.Nest_FailCode || []).some(c => c === 33), 90000, 300);
  log('nok seen', !!nok);
  await sleep(1500);
  await caption('Vision NOK 33 "seal inverted": the part gets no more operations and goes to the reject / rework lane at P6');
  await sleep(9000);
  const bad = nok ? (nok.Nest_Serial[(nok.Nest_FailCode || []).indexOf(33)]) : null;
  await waitFor(s => (s._scene.reject_lane || []).length > 0 || s._scene.operator.task !== 'idle', 40000);
  await caption('The operator takes it to the bench for rework; it re-enters with a reduced route (vision, screws, EOL) set by the MES');
  await sleep(6000);
  if (bad) {
    await page.fill('#serial', bad);
    await page.click('text=Look up');
    await caption(`Traceability: every serial has its station results, press curves, screw torques, EOL data and timestamps (${bad})`);
    await page.evaluate(() => document.querySelector('#gen').scrollIntoView({ block: 'center' }));
    await sleep(10000);
    await page.evaluate(() => window.scrollTo(0, 0));
  }

  // ---------------------------------------------------------------- 5. E-stop
  log('estop');
  await caption('E-stop: dual-channel, power removed through the monitored safety contactors; releasing it is not enough to restart');
  await page.click('#es1');
  await sleep(6000);
  await page.click('#es1');
  await sleep(2500);
  await caption('Safety reset at the cell, fault reset, Start: production resumes where it stopped');
  await page.click('text=Safety reset (blue button)');
  await sleep(1500);
  await page.click('text=Fault reset');
  await sleep(1500);
  await page.click('button:has-text("Start")');
  await sleep(7000);

  // ---------------------------------------------------------------- 6. KPIs
  await tab('eol');
  await caption('Live KPIs from the PLC: cycle time, OEE (availability x performance x quality) and first-pass yield, plus the station bottleneck');
  await sleep(10000);
  await caption('52 automated commissioning tests run this same program, faster than real time, before any hardware exists');
  await sleep(6000);
  await caption('');
  await sleep(1000);
  log('done');
  await ctx.close();
  await browser.close();
})();
