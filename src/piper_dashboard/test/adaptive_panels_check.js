/* Adaptive-panel check. Paste into the browser console of a running dashboard (or run via a browser tool).
 * Every panel is moved, one at a time, into a sandbox box of exact pixel sizes (6 widths x 6 heights) and
 * measured: no sideways spill, no panel forced wider than its box, no element sticking out of the body.
 * Prints the problems (expected: none) and, per panel and width, the shortest height that needs no scrolling.
 * Why a sandbox: gridstack does not resize panels from script while the grid is static.            */
(async () => {
  closeGuide();
  Object.keys(PANELS).forEach(id => { if (!mounted.has(id)) addPanel(id); });
  const b = (ui.filesMsg && ui.filesMsg.batches || [])[0]; if (b) send({ cmd: 'batch', user: user(), path: b });  // fill the Results panel
  await new Promise(r => setTimeout(r, 1500));
  const sb = document.createElement('div');
  sb.style.cssText = 'position:fixed;left:0;top:70px;z-index:100;background:#0f172a;overflow:hidden';
  document.body.appendChild(sb);
  const Ws = [200, 300, 420, 600, 900, 1400], Hs = [90, 150, 230, 340, 520, 760], rep = [];
  for (const id of Object.keys(PANELS)) {
    const item = document.querySelector(`.grid-stack-item[data-panel="${id}"]`); if (!item) continue;
    const content = item.querySelector('.grid-stack-item-content'), panel = content.querySelector('.panel');
    sb.appendChild(panel);
    for (const W of Ws) for (const H of Hs) {
      sb.style.width = W + 'px'; sb.style.height = H + 'px'; await new Promise(r => setTimeout(r, 90));
      const pb = panel.querySelector('.panel-body'), cw = pb.clientWidth, pr = pb.getBoundingClientRect();
      let clipped = 0;
      pb.querySelectorAll('*').forEach(n => { const r = n.getBoundingClientRect();
        if (r.width > 0 && r.height > 0 && getComputedStyle(n).position !== 'absolute' && r.right > pr.right + 2 && !n.closest('.scrollx') && !n.closest('select')) clipped++; });
      rep.push({ id, W, H, hx: pb.scrollWidth - cw, vy: pb.scrollHeight - pb.clientHeight, clipped, forced: cw > W });
    }
    content.appendChild(panel);
  }
  sb.remove();
  const bad = rep.filter(r => r.hx > 2 || r.clipped > 0 || r.forced);
  console.log(`${rep.length} panel/size combinations, ${bad.length} problems`, bad);
  const table = Object.keys(PANELS).map(id => id.padEnd(11) + Ws.map(W => { const ok = rep.filter(r => r.id === id && r.W === W && r.vy <= 2).map(r => r.H); return String(ok.length ? Math.min(...ok) : '>760').padStart(5); }).join(' '));
  console.log('shortest height with no scrolling (px)\nwidth:      ' + Ws.join('   ') + '\n' + table.join('\n'));
  return bad.length;
})();
