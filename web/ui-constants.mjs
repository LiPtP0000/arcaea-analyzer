export const FEATURE_NAMES=['burst', 'endurance', 'aim', 'arc', 'rhythm', 'coordination', 'multi', 'reading'];
export const FEATURE_LABELS={burst:"瞬时爆发",endurance:"耐力",aim:"定位难度",arc:"音弧控制",rhythm:"复杂节奏",coordination:"协调",multi:"多指处理",reading:"读谱"};
export const COMPONENT_LABELS={
  'burst.speedPeak':'爆发·短段速度','burst.movementPeak':'爆发·短段位移','burst.speedSustain':'爆发·持续速度','burst.movementSustain':'爆发·持续位移','burst.mixed':'爆发·变速与前置负荷','coordination.gapped':'协调·空拍纵连',
  'endurance.short':'短时耐力','endurance.long':'长时耐力','aim.p95':'定位时间加权P95',
  'arc.movement':'Arc移动','arc.turn':'Arc转向','coordination.cross':'协调·交叉',
  'coordination.triangle':'协调·三角','coordination.reach':'协调·出张','coordination.layers':'协调·天地',
  'coordination.rhythm':'协调·节奏异步','coordination.motion':'协调·运动异步','coordination.stability':'协调·长交互稳定',
  'reading.slow':'读谱·慢速','reading.sv':'读谱·变速','reading.occlusion':'读谱·遮挡',
  'multi.onsets':'多指·额外按压','multi.holding':'多指·持续占用','multi.motion':'多指·独立运动','multi.anchored':'多指·锚定下连续工作',
  'rhythm.pattern':'复杂节奏·节奏型','rhythm.metrical':'复杂节奏·非均分',
};
export const ASPECT_COLORS={aim:"#c5a4ff",endurance:"#edb677",arc:"#70cdbf",coordination:"#ed94b8",reading:"#84b9f3",rhythm:"#e2ca72",burst:"#ef917e",multi:"#acb9c9"};
