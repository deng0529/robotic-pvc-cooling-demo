export default function replay({parentElement, data}) {
  const {frames, paths} = data
  const button = parentElement.querySelector('#play')
  const seek = parentElement.querySelector('#seek')
  const last = frames.length - 1
  seek.max = last
  button.disabled = seek.disabled = !last
  let index = 0, timer, start, cleanup
  const stages = parentElement.querySelectorAll('[data-state]')
  function paint() {
    const frame = frames[index]
    for (const stage of stages) {
      if (stage.dataset.state === frame.state.split(' ')[0]) stage.setAttribute('aria-current', 'step')
      else stage.removeAttribute('aria-current')
    }
    seek.value = index
    seek.setAttribute("aria-valuetext", frame.time + " seconds, " + frame.state)
    cleanup = hx({parentElement, data: {...data, ...frame, path: paths[frame.key]}})
  }
  function stop() {
    cancelAnimationFrame(timer)
    timer = null
    button.textContent = index === last ? 'Replay' : 'Resume'
  }
  function step(now) {
    const before = index
    while (index < last && frames[index+1].at <= now-start) index++
    if (before !== index) paint()
    if (index === last) stop()
    else timer = requestAnimationFrame(step)
  }
  function play() {
    if (index === last) index = 0
    paint()
    start = performance.now() - frames[index].at
    button.textContent = 'Pause'
    timer = requestAnimationFrame(step)
  }
  button.onclick = () => timer ? stop() : play()
  seek.oninput = () => {index = Number(seek.value); stop(); paint()}
  if (last && !matchMedia('(prefers-reduced-motion: reduce)').matches) play()
  else {paint(); stop()}
  return () => {cancelAnimationFrame(timer); cleanup?.()}
}
