// Rendering client only. AFF parsing, scoring and measurements live in C++.
export async function request(path,body,signal){
 const response=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body),signal});
 const value=await response.json();if(!response.ok)throw new Error(value.error||`HTTP ${response.status}`);return value;
}
export function hydrate(payload){
 const {chart,result,extracted}=payload;result.chart=chart;
 const reading=extracted.details.reading;
 // Scene projection is requested from the native renderer on demand.
 reading.scene=async time=>(await request('/api/v1/scenes',{analysisId:payload.analysisId,time})).items;
 result.nativeAnalysisId=payload.analysisId;return payload;
}
export function demoAFF(mode='rests'){
 const lines=['AudioOffset:0','-','timing(0,160,4);'];
 if(mode==='arcs')for(let i=0;i<12;i++){const t=i*5000;lines.push(`arc(${t},${t+5000},${i%2},${1-i%2},siso,0.2,0.8,0,none,false);`);}
 else{for(let i=0;i<240;i++){const t=mode==='steady'?i*250:i<120?i*125:45000+(i-120)*125;lines.push(`(${t},${i%4+1});`);}lines.push('arc(18000,26000,0,1,sisi,0.2,0.8,0,none,false);','hold(28000,32000,2);');}
 return {text:lines.join('\n'),durationMs:60000,title:{rests:'间歇输出',steady:'持续输出',arcs:'只有 Arc，也没有休息'}[mode]};
}
