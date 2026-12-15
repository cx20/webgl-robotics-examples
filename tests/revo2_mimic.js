// Paste into the console on the running Revo2 Index Finger sample.
(function () {
  'use strict';
  const demo = window.revo2MimicDemo;
  if (!demo) throw new Error('The Revo2 mimic sample has not loaded.');
  const slider = document.getElementById('input');
  const results = [];
  function close(label, actual, expected) {
    if (Math.abs(actual - expected) > 1e-4 || !Number.isFinite(actual)) {
      throw new Error(label + ': expected ' + expected + ', got ' + actual);
    }
    results.push(label);
  }
  const check = (input, expected) => {
    slider.value = String(input);
    slider.dispatchEvent(new Event('input'));
    const pose = demo.pose();
    close(input + '° proximal', pose.proximal, input);
    close(input + '° distal local', pose.distal, expected);
    const r = (d) => d * Math.PI / 180;
    close(input + '° fingertip x', pose.tip[0], 1.48 * Math.sin(r(input)) + 1.14 * Math.sin(r(input + expected)));
    close(input + '° fingertip y', pose.tip[1], 0.64 + 1.48 * Math.cos(r(input)) + 1.14 * Math.cos(r(input + expected)));
  };
  document.getElementById('defaults').click();
  const hand = document.getElementById('hand');
  if (hand.checked) hand.click();
  check(0, 0);
  check(30, 34.65);
  check(60, 69.3);
  const proximalLimit = 1.41 * 180 / Math.PI;
  check(proximalLimit, 1.41 * 1.155 * 180 / Math.PI);
  const gain = document.getElementById('gain');
  gain.value = '2';
  gain.dispatchEvent(new Event('input'));
  check(30, 60);
  check(60, 1.63 * 180 / Math.PI);
  hand.click();
  close('Five fingers', demo.pose().visibleFingers, 5);
  check(30, 60);
  hand.click();
  close('Index only', demo.pose().visibleFingers, 1);
  document.getElementById('reset').click();
  close('Reset restores multiplier', demo.pose().distal, 34.65);
  close('Reset restores 30°', demo.pose().proximal, 30);
  return { passed: results.length, results };
}());
