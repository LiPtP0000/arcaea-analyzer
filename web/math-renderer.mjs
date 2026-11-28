import katex from './vendor/katex/katex.mjs';
export function renderFormula(element,source){
  element.classList.add('math-block');element.dataset.tex=source;
  katex.render(source,element,{displayMode:true,throwOnError:true,trust:false,strict:'error',output:'htmlAndMathml'});
}
