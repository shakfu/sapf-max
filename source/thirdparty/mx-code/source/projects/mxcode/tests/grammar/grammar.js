// SPDX-License-Identifier: MIT
// tree-sitter-mini: a bracketed test language for the TsSyntax unit tests.
// Regenerate src/ with `tree-sitter generate` in this directory.
module.exports = grammar({
  name: 'mini',
  extras: $ => [/\s/, $.comment],
  rules: {
    source_file: $ => repeat($._item),
    _item: $ => choice($.list, $.vector, $.block, $.call, $.identifier, $.number, $.string),
    list: $ => seq('(', repeat($._item), ')'),
    vector: $ => seq('[', repeat($._item), ']'),
    block: $ => seq('{', repeat($._item), '}'),
    call: $ => seq('@(', repeat($._item), ')'),
    identifier: $ => /[A-Za-z_][A-Za-z0-9_]*/,
    number: $ => /\d+/,
    string: $ => seq('"', repeat(choice($.escape, token.immediate(prec(1, /[^"\\\n]+/)))), token.immediate('"')),
    escape: $ => token.immediate(/\\./),
    comment: $ => token(seq('#', /.*/)),
  },
});
