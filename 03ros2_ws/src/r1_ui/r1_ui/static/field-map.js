function drawCompetitionField(canvas, field, plan, status, selectedZone) {
  const {width, height} = canvas.getBoundingClientRect();
  if (width < 80 || height < 80) return;
  const ratio = window.devicePixelRatio || 1;
  const pixelsWide = Math.round(width * ratio);
  const pixelsHigh = Math.round(height * ratio);
  if (canvas.width !== pixelsWide || canvas.height !== pixelsHigh) {
    canvas.width = pixelsWide;
    canvas.height = pixelsHigh;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(ratio,0,0,ratio,0,0);
  ctx.fillStyle = "#edf2f8";
  ctx.fillRect(0,0,width,height);

  const label = (value, x, y, color="#344560", weight=600, fontSize=11) => {
    ctx.font = `${weight} ${fontSize}px system-ui, "Noto Sans CJK SC", sans-serif`;
    ctx.fillStyle = color;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(value, x, y);
  };
  if (!field) {
    label("等待场地地图", width / 2, height / 2);
    return;
  }
  const fieldSize = field.size_mm;
  const scale = Math.min((width - 24) / (fieldSize + 490), (height - 44) / fieldSize);
  const size = fieldSize * scale;
  const originX = (width - size - 170 * scale) / 2;
  const originY = (height - size) / 2;
  const point = (x, y) => [originX + x * scale, originY + (fieldSize - y) * scale];
  const line = (start, end, color, stroke=1, dash=[]) => {
    ctx.beginPath(); ctx.moveTo(...start); ctx.lineTo(...end);
    ctx.strokeStyle = color; ctx.lineWidth = stroke; ctx.setLineDash(dash);
    ctx.stroke(); ctx.setLineDash([]);
  };
  const box = ([left, bottom, right, top], fill, edge) => {
    const [x1, y1] = point(left, top), [x2, y2] = point(right, bottom);
    ctx.fillStyle = fill; ctx.fillRect(x1, y1, x2-x1, y2-y1);
    ctx.strokeStyle = edge; ctx.lineWidth = 1;
    ctx.strokeRect(x1, y1, x2-x1, y2-y1);
  };
  const circle = (x, y, radius, fill, edge, stroke=1) => {
    ctx.beginPath(); ctx.arc(x, y, radius, 0, 2 * Math.PI);
    if (fill) { ctx.fillStyle = fill; ctx.fill(); }
    ctx.strokeStyle = edge; ctx.lineWidth = stroke; ctx.stroke();
  };

  box([0,0,fieldSize,fieldSize], "#dbe2ec", "#8191a6");
  const middle = fieldSize / 2;
  line(point(middle,0), point(middle,fieldSize), "#a0aec0", 1, [4, 5]);
  line(point(0,middle), point(fieldSize,middle), "#a0aec0", 1, [4, 5]);
  for (const bounds of field.no_drive) {
    box(bounds, "#f9eabd", "#c4aa6b");
    const [left, bottom, right, top] = bounds;
    label("禁行区", ...point((left+right)/2,(bottom+top)/2), "#725c30", 600, 10);
  }
  for (const item of field.start_zones) {
    const [left, bottom, right, top] = item.rect;
    const selected = item.zone === selectedZone;
    box(item.rect, selected ? "#2854bd" : "#b9cdf9", selected ? "#1c3d8d" : "#6784bf");
    label(String(item.zone).padStart(2,"0"), ...point((left+right)/2,top-62),
      selected ? "#fff" : "#27457d", 750, 10);
  }
  const stations = field.stations;
  for (const station of [stations.rough, stations.storage]) {
    box(station.rect, "#f9fbfd", "#8797ab");
    for (const ring of station.rings) {
      const [x,y] = point(...ring);
      circle(x, y, 48 * scale, null, "#64778e");
      circle(x, y, 30 * scale, null, "#64778e");
    }
  }
  box(stations.qr.rect, "#30455d", "#26384e");
  for (const o of field.obstacles || []) {
    if (!o.enabled) continue;
    const {x_mm:x, y_mm:y, width_mm:w, height_mm:h} = o;
    if (o.shape === "circle") circle(...point(x,y), o.diameter_mm*scale/2,"#bd313e","#53131b");
    else box([x-w/2,y-h/2,x+w/2,y+h/2],"#bd313e","#53131b");
  }
  const qrLabel = point((stations.qr.rect[0]+stations.qr.rect[2])/2,0);
  label("二维码板", qrLabel[0], qrLabel[1] + 13);
  const storageLabel = point(middle,fieldSize);
  label("暂存区", storageLabel[0], storageLabel[1] - 12);
  const roughLabel = point(0,middle);
  ctx.save();
  ctx.translate(roughLabel[0] - 11, roughLabel[1]);
  ctx.rotate(-Math.PI / 2);
  label("粗加工区", 0, 0);
  ctx.restore();

  const table = stations.turntable;
  const [tableX, tableY] = point(...table.center);
  const radius = table.diameter_mm * scale / 2;
  const pitchRadius = table.pitch_diameter_mm * scale / 2;
  circle(tableX, tableY, radius, "#f6dabc", "#ad7442", 1.5);
  ctx.setLineDash([3,3]);
  circle(tableX, tableY, pitchRadius, null, "#aa835b");
  ctx.setLineDash([]);
  for (let slot = 0; slot < 3; slot++) {
    const angle = (slot * 120 + 30) * Math.PI / 180;
    circle(tableX + pitchRadius*Math.cos(angle), tableY + pitchRadius*Math.sin(angle),
      25*scale, "#fff2df", "#a7794f");
  }
  label("原料转盘", tableX, tableY + radius + 11, "#714924", 700, 10);
  label(`Ø${table.diameter_mm}`, tableX, tableY + radius + 23, "#714924", 500, 9);

  if (plan?.points?.length) {
    const samples = plan.points.map(sample => point(sample.x,sample.y));
    ctx.beginPath();
    ctx.moveTo(...samples[0]);
    for (const sample of samples.slice(1)) ctx.lineTo(...sample);
    ctx.lineJoin = "round";
    ctx.lineCap = "round";
    ctx.strokeStyle = "#f9fbff"; ctx.lineWidth = 6; ctx.stroke();
    ctx.strokeStyle = "#274fc4"; ctx.lineWidth = 3; ctx.stroke();

    const groups = new Map();
    (plan.checkpoints || []).forEach((checkpoint,index) => {
      const key = `${checkpoint.x},${checkpoint.y}`;
      if (!groups.has(key)) groups.set(key, {checkpoint, indices:[]});
      groups.get(key).indices.push(index + 1);
    });
    for (const {checkpoint,indices} of groups.values()) {
      const [x,y] = point(checkpoint.x,checkpoint.y);
      circle(x, y, indices.length > 1 ? 11 : 8, "#fff", "#29499f", 1.5);
      label(indices.join("/"), x, y, "#243d7a", 700, 9);
    }
  }

  const scaleY = originY + size + 13;
  const scaleX = originX + 525 * scale;
  line([scaleX-500*scale,scaleY],[scaleX,scaleY],"#526780",2);
  label("500 mm",scaleX + 24,scaleY,"#526780",550,9);
  label("↑ Y",originX + size - 12,originY - 10,"#526780",650,10);

  if (status.map_pose_valid && status.x != null && status.y != null && status.yaw != null) {
    const [x,y] = point(status.x,status.y);
    const half = 140 * scale;
    const length = 145 * scale;
    ctx.save();
    ctx.translate(x,y);
    ctx.rotate(-(status.shell_yaw ?? status.yaw) * Math.PI / 180);
    ctx.fillStyle = "#12483c";
    ctx.fillRect(-half,-length,2*half,2*length);
    ctx.strokeStyle = "#63dcac";
    ctx.lineWidth = 2; ctx.strokeRect(-half,-length,2*half,2*length);
    ctx.beginPath();
    ctx.moveTo(0,-half*.73);
    ctx.lineTo(half*.52,half*.3);
    ctx.lineTo(-half*.52,half*.3);
    ctx.closePath();
    ctx.fillStyle = "#d0fce9";
    ctx.fill();
    ctx.restore();
  }
}
