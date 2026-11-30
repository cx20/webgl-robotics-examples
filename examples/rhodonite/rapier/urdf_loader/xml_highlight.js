// Syntax colours for XML text. tokens(text) splits a text into pieces of the
// kinds 'comment', 'meta', 'punctuation', 'tag', 'attribute', 'value' and
// 'text'; the pieces joined give the text again. html(text) wraps the pieces
// in spans with the classes xml-comment, xml-tag and so on. The text does not
// have to be well-formed. It does not depend on a rendering or physics engine.
const XmlHighlight = (function () {
    const NAME = /[^\s<>\/=]*/y;
    const ATTRIBUTE = /[^\s<>\/="']+/y;
    const SPACE = /\s+/y;

    function tokens(text) {
        const result = [];
        const length = text.length;
        let index = 0;

        function push(kind, end) {
            if (end > index) {
                result.push([kind, text.slice(index, end)]);
                index = end;
            }
        }

        // End of the piece that `pattern` matches at the current position.
        function match(pattern) {
            pattern.lastIndex = index;
            const found = pattern.exec(text);
            return found ? index + found[0].length : index;
        }

        // End of a piece that runs up to and including `marker`, or to the
        // end of the text while the marker is not typed yet.
        function through(marker, from) {
            const found = text.indexOf(marker, from);
            return found === -1 ? length : found + marker.length;
        }

        while (index < length) {
            if (text.startsWith('<!--', index)) {
                push('comment', through('-->', index + 4));
            } else if (text.startsWith('<![CDATA[', index)) {
                push('text', through(']]>', index + 9));
            } else if (text.startsWith('<?', index)) {
                push('meta', through('?>', index + 2));
            } else if (text.startsWith('<!', index)) {
                push('meta', through('>', index + 2));
            } else if (text[index] === '<') {
                push('punctuation', index + (text[index + 1] === '/' ? 2 : 1));
                push('tag', match(NAME));
                // Attributes, up to the end of the tag. A new "<" starts the
                // next tag, so an unfinished tag colours no more than itself.
                while (index < length && text[index] !== '<') {
                    const character = text[index];
                    if (character === '>') {
                        push('punctuation', index + 1);
                        break;
                    }
                    if (character === '/' || character === '=') {
                        push('punctuation', index + 1);
                    } else if (character === '"' || character === "'") {
                        let end = index + 1;
                        while (end < length && text[end] !== character && text[end] !== '<') {
                            end++;
                        }
                        push('value', end < length && text[end] === character ? end + 1 : end);
                    } else if (/\s/.test(character)) {
                        push('text', match(SPACE));
                    } else {
                        push('attribute', match(ATTRIBUTE));
                    }
                }
            } else {
                const next = text.indexOf('<', index);
                push('text', next === -1 ? length : next);
            }
        }
        return result;
    }

    function escape(piece) {
        return piece.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
    }

    function html(text) {
        return tokens(text).map(function (token) {
            return token[0] === 'text' ? escape(token[1])
                : '<span class="xml-' + token[0] + '">' + escape(token[1]) + '</span>';
        }).join('');
    }

    return Object.freeze({ tokens: tokens, html: html });
})();
