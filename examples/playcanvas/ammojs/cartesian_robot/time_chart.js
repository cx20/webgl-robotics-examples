// Scrolling time charts on 2D canvases. Every chart shares the same series,
// time window and hover position. Series colors identify the lines; all text
// uses the text inks. A sample value of null leaves a gap in its line.
const TimeCharts = (function () {
    const INK = '#191919';
    const SECONDARY_INK = '#666666';
    const GRID = '#e7e7e7';
    const AXIS = '#c2c2c2';
    const SURFACE = '#ffffff';
    const FONT = '11px system-ui, sans-serif';
    // The right margin holds the end labels, which can name every series.
    const MARGIN = { left: 34, right: 84, top: 8, bottom: 18 };
    // End labels closer than this are merged into one label.
    const LABEL_GAP = 13;
    // Keyboard step of the hover position, in seconds.
    const KEY_STEP = 0.1;

    function element(tag, className, text) {
        const node = document.createElement(tag);
        if (className) {
            node.className = className;
        }
        if (text !== undefined) {
            node.textContent = text;
        }
        return node;
    }

    function format(value, unit) {
        if (value === null) {
            return 'none';
        }
        return (Math.abs(value) >= 100 ? value.toFixed(0)
            : Math.abs(value) >= 10 ? value.toFixed(1) : value.toFixed(2)) + ' ' + unit;
    }

    function create(root, config) {
        const samples = [];
        // Age of the hovered sample in seconds, or null without hover.
        let hoverAge = null;
        let hoverChart = null;
        let pointer = null;

        const legend = element('div', 'chart-legend');
        for (const series of config.series) {
            const item = element('span', 'chart-key');
            const stroke = element('i');
            stroke.style.background = series.color;
            item.append(stroke, document.createTextNode(series.name));
            legend.appendChild(item);
        }
        const row = element('div', 'chart-row');
        const tooltip = element('div', 'chart-tooltip');
        tooltip.hidden = true;
        root.append(legend, row, tooltip);

        const charts = config.charts.map(function (spec) {
            const figure = element('figure', 'chart');
            const caption = element('figcaption', '', spec.title + ' ');
            caption.appendChild(element('small', '', spec.unit));
            const canvas = element('canvas');
            canvas.tabIndex = 0;
            canvas.setAttribute('role', 'img');
            canvas.setAttribute('aria-label', spec.title + ' in ' + spec.unit + ' over the last ' +
                config.seconds + ' seconds. Use the left and right arrow keys to read values.');
            figure.append(caption, canvas);
            row.appendChild(figure);
            const chart = { spec: spec, canvas: canvas, context: canvas.getContext('2d'), scale: 1 };
            canvas.addEventListener('pointermove', function (event) {
                const bounds = canvas.getBoundingClientRect();
                const plotWidth = bounds.width - MARGIN.left - MARGIN.right;
                const fraction = (event.clientX - bounds.left - MARGIN.left) / plotWidth;
                hoverAge = (1 - Math.min(Math.max(fraction, 0), 1)) * config.seconds;
                hoverChart = chart;
                pointer = { x: event.clientX, y: event.clientY };
            });
            canvas.addEventListener('pointerleave', function () {
                if (document.activeElement !== canvas) {
                    hoverAge = null;
                }
                pointer = null;
            });
            canvas.addEventListener('focus', function () {
                hoverAge = hoverAge === null ? 0 : hoverAge;
                hoverChart = chart;
            });
            canvas.addEventListener('blur', function () {
                hoverAge = null;
            });
            canvas.addEventListener('keydown', function (event) {
                if (event.key === 'ArrowLeft' || event.key === 'ArrowRight') {
                    const step = event.key === 'ArrowLeft' ? KEY_STEP : -KEY_STEP;
                    hoverAge = Math.min(Math.max((hoverAge || 0) + step, 0), config.seconds);
                    hoverChart = chart;
                    pointer = null;
                    event.preventDefault();
                } else if (event.key === 'Escape') {
                    canvas.blur();
                }
            });
            return chart;
        });

        function latestTime() {
            return samples.length ? samples[samples.length - 1].time : 0;
        }

        // Sample closest to the hover position.
        function hoveredSample() {
            if (hoverAge === null || !samples.length) {
                return null;
            }
            const time = latestTime() - hoverAge;
            let best = samples[0];
            for (const sample of samples) {
                if (Math.abs(sample.time - time) < Math.abs(best.time - time)) {
                    best = sample;
                }
            }
            return best;
        }

        // Symmetric value range of a chart: fixed, or the smallest listed
        // scale that contains every visible value.
        function rangeOf(spec) {
            if (spec.range) {
                return spec.range;
            }
            let peak = 0;
            for (const sample of samples) {
                for (const index of spec.series) {
                    peak = Math.max(peak, Math.abs(sample[spec.key][index] || 0));
                }
            }
            const scale = spec.scales.find(function (value) { return value >= peak; }) ||
                spec.scales[spec.scales.length - 1];
            return [-scale, scale];
        }

        function drawChart(chart, hovered) {
            const spec = chart.spec;
            const canvas = chart.canvas;
            const context = chart.context;
            const width = canvas.clientWidth;
            const height = canvas.clientHeight;
            const ratio = window.devicePixelRatio || 1;
            if (canvas.width !== Math.round(width * ratio) ||
                canvas.height !== Math.round(height * ratio)) {
                canvas.width = Math.round(width * ratio);
                canvas.height = Math.round(height * ratio);
            }
            context.setTransform(ratio, 0, 0, ratio, 0, 0);
            context.clearRect(0, 0, width, height);
            const left = MARGIN.left;
            const right = width - MARGIN.right;
            const top = MARGIN.top;
            const bottom = height - MARGIN.bottom;
            if (right <= left || bottom <= top) {
                return;
            }
            const range = rangeOf(spec);
            const now = latestTime();
            const x = function (time) {
                return right - (now - time) / config.seconds * (right - left);
            };
            const y = function (value) {
                return bottom - (value - range[0]) / (range[1] - range[0]) * (bottom - top);
            };
            const clampY = function (value) {
                return Math.min(Math.max(y(value), top), bottom);
            };

            // Grid, axis labels and the torque limit.
            context.font = FONT;
            context.lineWidth = 1;
            context.textBaseline = 'middle';
            context.textAlign = 'right';
            const ticks = spec.ticks || [range[0], 0, range[1]];
            for (const tick of ticks) {
                const line = Math.round(y(tick)) + 0.5;
                context.strokeStyle = tick === 0 ? AXIS : GRID;
                context.beginPath();
                context.moveTo(left, line);
                context.lineTo(right, line);
                context.stroke();
                context.fillStyle = SECONDARY_INK;
                context.fillText(String(tick), left - 6, line);
            }
            context.textBaseline = 'top';
            for (let age = 0; age <= config.seconds; age += config.seconds / 2) {
                context.textAlign = age === 0 ? 'right' : age === config.seconds ? 'left' : 'center';
                context.fillText(age === 0 ? 'now' : '-' + age + ' s',
                    x(now - age), bottom + 5);
            }
            const limit = spec.limit ? spec.limit() : null;
            if (limit !== null) {
                context.strokeStyle = AXIS;
                context.fillStyle = SECONDARY_INK;
                context.textAlign = 'left';
                context.textBaseline = 'bottom';
                for (const value of [limit, -limit]) {
                    if (value > range[0] && value < range[1]) {
                        const line = Math.round(y(value)) + 0.5;
                        context.beginPath();
                        context.moveTo(left, line);
                        context.lineTo(right, line);
                        context.stroke();
                    }
                }
                if (limit < range[1]) {
                    context.fillText('limit', left + 4, y(limit) - 2);
                }
            }

            // Series lines, clipped to the plot.
            context.save();
            context.beginPath();
            context.rect(left, top - 1, right - left, bottom - top + 2);
            context.clip();
            context.lineWidth = 2;
            context.lineJoin = 'round';
            context.lineCap = 'round';
            for (const index of spec.series) {
                context.strokeStyle = config.series[index].color;
                context.beginPath();
                let drawing = false;
                for (const sample of samples) {
                    const value = sample[spec.key][index];
                    if (value === null) {
                        drawing = false;
                    } else if (drawing) {
                        context.lineTo(x(sample.time), y(value));
                    } else {
                        context.moveTo(x(sample.time), y(value));
                        drawing = true;
                    }
                }
                context.stroke();
            }
            context.restore();

            // Markers with a surface ring, on the hovered sample or the latest one.
            const marked = hovered || samples[samples.length - 1];
            if (marked) {
                const px = x(marked.time);
                if (hovered) {
                    context.strokeStyle = SECONDARY_INK;
                    context.lineWidth = 1;
                    context.beginPath();
                    context.moveTo(Math.round(px) + 0.5, top);
                    context.lineTo(Math.round(px) + 0.5, bottom);
                    context.stroke();
                }
                for (const index of spec.series) {
                    if (marked[spec.key][index] === null) {
                        continue;
                    }
                    context.beginPath();
                    context.arc(px, clampY(marked[spec.key][index]), 4, 0, 2 * Math.PI);
                    context.fillStyle = config.series[index].color;
                    context.fill();
                    context.lineWidth = 2;
                    context.strokeStyle = SURFACE;
                    context.stroke();
                }
            }

            // End labels. Lines that end together share one label.
            const latest = samples[samples.length - 1];
            if (latest) {
                const ends = spec.series.filter(function (index) {
                    return latest[spec.key][index] !== null;
                }).map(function (index) {
                    return { y: clampY(latest[spec.key][index]), index: index };
                }).sort(function (a, b) { return a.y - b.y; });
                const groups = [];
                for (const end of ends) {
                    const group = groups[groups.length - 1];
                    if (group && end.y - group.last < LABEL_GAP) {
                        group.series.push(end.index);
                        group.sum += end.y;
                        group.last = end.y;
                    } else {
                        groups.push({ series: [end.index], sum: end.y, last: end.y });
                    }
                }
                context.fillStyle = INK;
                context.textAlign = 'left';
                context.textBaseline = 'middle';
                for (const group of groups) {
                    const text = group.series.sort(function (a, b) { return a - b; })
                        .map(function (index) { return config.series[index].label; }).join(' ');
                    context.fillText(text, right + 9, group.sum / group.series.length);
                }
            }
        }

        // One tooltip lists every series of the hovered chart: value first.
        function updateTooltip(hovered) {
            if (!hovered || !hoverChart) {
                tooltip.hidden = true;
                return;
            }
            const spec = hoverChart.spec;
            tooltip.replaceChildren();
            const age = latestTime() - hovered.time;
            tooltip.appendChild(element('div', 'chart-tooltip-title',
                spec.title + (age < 0.05 ? ', now' : ', ' + age.toFixed(1) + ' s ago')));
            for (const index of spec.series) {
                const line = element('div', 'chart-tooltip-row');
                const stroke = element('i');
                stroke.style.background = config.series[index].color;
                line.append(stroke,
                    element('strong', '', format(hovered[spec.key][index], spec.unit)),
                    element('span', '', config.series[index].name));
                tooltip.appendChild(line);
            }
            tooltip.hidden = false;
            const rootBounds = root.getBoundingClientRect();
            const canvasBounds = hoverChart.canvas.getBoundingClientRect();
            const plotWidth = canvasBounds.width - MARGIN.left - MARGIN.right;
            const anchorX = pointer ? pointer.x
                : canvasBounds.left + MARGIN.left + (1 - hoverAge / config.seconds) * plotWidth;
            let leftEdge = anchorX - rootBounds.left + 12;
            if (leftEdge + tooltip.offsetWidth > rootBounds.width - 4) {
                leftEdge = anchorX - rootBounds.left - 12 - tooltip.offsetWidth;
            }
            tooltip.style.left = Math.max(4, leftEdge) + 'px';
            // Above the chart, so that it never covers the lines it describes.
            tooltip.style.top = (canvasBounds.top - rootBounds.top -
                tooltip.offsetHeight - 6) + 'px';
        }

        return {
            samples: samples,
            push: function (sample) {
                samples.push(sample);
                while (samples.length && sample.time - samples[0].time > config.seconds) {
                    samples.shift();
                }
            },
            clear: function () {
                samples.length = 0;
            },
            draw: function () {
                const hovered = hoveredSample();
                for (const chart of charts) {
                    drawChart(chart, hovered);
                }
                updateTooltip(hovered);
            }
        };
    }

    return { create: create };
})();
