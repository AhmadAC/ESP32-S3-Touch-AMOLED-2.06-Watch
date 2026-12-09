// Draws the hour/minute digits on a 410x502 canvas the way the watch lays them out, and reports hit boxes for dragging.
//
// Firmware: two labels, each lv_obj_align(CENTER, x, y); the label box is one text line tall (font line height),
// the baseline sits `descent` above its bottom. Built-in font: line height 118, baseline 2 (from lv_font_conv).

import { WF_W, WF_H } from '../config.js';
import { BUILTIN_SIZE } from './model.js';
import { familyFor } from './fonts.js';

const BUILTIN_ASC = 116, BUILTIN_DESC = 2;

export function layoutClock(ctx, cfg, date) {
  const builtin = cfg.font === 'builtin';
  const size = builtin ? BUILTIN_SIZE : cfg.size;
  ctx.font = `400 ${size}px ${familyFor(cfg.font)}`;
  const items = [
    { key: 'h', text: String(date.getHours()), x: cfg.hx, y: cfg.hy, color: cfg.hc },
    { key: 'm', text: String(date.getMinutes()).padStart(2, '0'), x: cfg.mx, y: cfg.my, color: cfg.mc }
  ];
  for (const it of items) {
    const m = ctx.measureText(it.text);
    const asc = builtin ? BUILTIN_ASC : (m.fontBoundingBoxAscent ?? size * 0.9);
    const desc = builtin ? BUILTIN_DESC : (m.fontBoundingBoxDescent ?? size * 0.22);
    const cx = WF_W / 2 + it.x, cy = WF_H / 2 + it.y, h = asc + desc;
    Object.assign(it, { w: m.width, h, left: cx - m.width / 2, top: cy - h / 2, baseline: cy - h / 2 + asc });
  }
  return items;
}

/** opts.guides: dashed outline around each label; opts.active: key ('h'|'m') drawn with a solid outline. */
export function drawClock(ctx, cfg, date, opts) {
  opts = opts || {};
  const items = layoutClock(ctx, cfg, date);
  ctx.save();
  ctx.textAlign = 'center'; ctx.textBaseline = 'alphabetic';
  for (const it of items) {
    ctx.fillStyle = it.color;
    ctx.fillText(it.text, it.left + it.w / 2, it.baseline);
  }
  if (opts.guides) {
    ctx.lineWidth = 2;
    for (const it of items) {
      ctx.strokeStyle = it.key === opts.active ? 'rgba(45,226,192,.95)' : 'rgba(255,255,255,.28)';
      ctx.setLineDash(it.key === opts.active ? [] : [8, 6]);
      ctx.strokeRect(it.left, it.top, it.w, it.h);
    }
  }
  ctx.restore();
  return items;
}
