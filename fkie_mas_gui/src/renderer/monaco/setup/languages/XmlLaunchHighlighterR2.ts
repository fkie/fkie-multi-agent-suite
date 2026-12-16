import { languages } from "monaco-editor";

const tagsArray = [
  "launch",
  "include",
  "group",
  "let",
  "arg",
  "executable",
  "param",
  "remap",
  "env",
  "set_env",
  "unset_env",
  "push_ros_namespace",
  "timer",
  "node_container",
  "node",
  "load_composable_node",
  "composable_node",
  "extra_arg",
  "\\?xml",
];

const tagNames = [...tagsArray].sort((a, b) => b.length - a.length).join("|");

type Rules = languages.IMonarchLanguageRule[];

// handling for all attributes
function attributeRules(attrs: string): Rules {
  return [
    [
      new RegExp(`(${attrs})(\\s*=\\s*)(")`),
      ["attribute.name", "delimiter", { token: "attribute.value", bracket: "@open", next: "@value" }],
    ],
    [
      new RegExp(`(${attrs})(\\s*=\\s*)(')`),
      ["attribute.name", "delimiter", { token: "attribute.value", bracket: "@open", next: "@value_sq" }],
    ],
    // Fallback: unknown attributes
    [
      /([\w:.-]+)(\s*=\s*)(")/,
      ["attribute.name.unknown", "delimiter", { token: "attribute.value", bracket: "@open", next: "@value" }],
    ],
    [
      /([\w:.-]+)(\s*=\s*)(')/,
      ["attribute.name.unknown", "delimiter", { token: "attribute.value", bracket: "@open", next: "@value_sq" }],
    ],
  ];
}

// Substitutions-States, for "..." and for '...'-attributes
function substStates(suffix: string, quote: '"' | "'"): Record<string, Rules> {
  const inner = quote === '"' ? "'" : '"'; // allowed quote-sign
  const str = new RegExp(`${inner}(?:[^${inner}\\\\]|\\\\.)*${inner}`);
  const text = new RegExp(`[^()$${quote}${inner}]+`);

  const common: Rules = [
    [/\$\(/, { token: "delimiter.start", bracket: "@open", next: `@subst${suffix}` }], // nested
    [str, "subst.arg"],
    [text, "subst.arg"],
    [/\$/, "subst.arg"],
    // Recovery when substitution is not closed: End of attribute detected
    [new RegExp(quote), { token: "attribute.value", next: "@popall" }],
  ];

  return {
    [`subst${suffix}`]: [
      [/\s+/, ""],
      [/(@qualifiedSubs)/, { token: "subst.key", switchTo: `@substArgs${suffix}` }],
      [/[^\s()$'"]+/, { token: "subst.key.unknown", switchTo: `@substArgs${suffix}` }],
      [/\)/, { token: "delimiter.end", bracket: "@close", next: "@pop" }], // $()
      ...common,
    ],
    [`substArgs${suffix}`]: [
      [/\(/, { token: "subst.arg", next: `@substParen${suffix}` }],
      [/\)/, { token: "delimiter.end", bracket: "@close", next: "@pop" }],
      ...common,
    ],
    [`substParen${suffix}`]: [
      [/\(/, { token: "subst.arg", next: `@substParen${suffix}` }],
      [/\)/, { token: "subst.arg", next: "@pop" }],
      ...common,
    ],
  };
}

export const Ros2XmlLanguage: languages.IMonarchLanguage = {
  defaultToken: "",
  ignoreCase: false,

  qualifiedTags: new RegExp(`(?:${tagNames})(?![\\w-])`),
  qualifiedSubs: /(?:find-pkg-prefix|find-pkg-share|find-exec|exec-in-package|var|env|eval|dirname|command)(?![\w-])/,

  qualified_launch_attrs: /version/,
  qualified_include_attrs: /if|unless|file/,
  qualified_arg_attrs: /if|unless|name|value|default|description/,
  qualified_let_attrs: /if|unless|name|value/,
  qualified_executable_attrs: /if|unless|cmd|cwd|name|args|launch-prefix|output|shell|sigkill_timeout|sigterm_timeout/,
  qualified_node_attrs: /if|unless|pkg|exec|name|args|respawn|required|ros_args|namespace|output|cwd|launch-prefix/,
  qualified_node_container_attrs: /if|unless|pkg|exec|name|args|respawn|required|namespace|output|cwd|launch-prefix/,
  qualified_param_attrs: /name|value|from|allow_substs|value-sep/,
  qualified_extra_arg_attrs: /if|unless|name|value/,
  qualified_remap_attrs: /from|to/,
  qualified_env_attrs: /name|value/,
  qualified_set_env_attrs: /if|unless|name|value/,
  qualified_group_attrs: /if|unless|scoped/,
  qualified_unset_env_attrs: /if|unless|name/,
  qualified_push_ros_namespace_attrs: /if|unless|namespace/,
  qualified_timer_attrs: /period/,
  qualified_load_composable_node_attrs: /if|unless|target/,
  qualified_composable_node_attrs: /if|unless|name|namespace|pkg|plugin/,
  qualified_xml_attrs: /version|encoding/,

  // The main tokenizer for our languages
  tokenizer: {
    root: [
      // Opening tags with their corresponding attribute options
      // for each attribute in 'tagsArray' you have to define a 'qualified_{attribute}_attrs'
      // just: opening tags, closing tags, comments, unknown tags
      ...tagsArray.map((tag) => {
        const state = tag.replace("\\?", "");
        return [
          new RegExp(`(<)(${tag})(?![\\w-])`),
          [
            { token: "delimiter.start", bracket: "@open" },
            { token: "tag", bracket: "@open", next: `@${state}` },
          ],
        ] as languages.IMonarchLanguageRule;
      }),
      [
        /(<)(\/)(@qualifiedTags)(\s*)(>)/,
        [
          { token: "delimiter.start", bracket: "@open" },
          { token: "tag", bracket: "@close" },
          { token: "tag", bracket: "@close" },
          "",
          { token: "delimiter.end", bracket: "@close" },
        ],
      ],
      [/<!--/, "comment", "@comment"],
      [/<[^>]+\/>/, { token: "tag.unknown" }],
      [/<[^>]+>/, { token: "tag.unknown" }],
    ],

    // one state with its attributes per day
    ...Object.assign(
      {},
      ...tagsArray.map((tag) => {
        const state = tag.replace("\\?", "");
        return {
          [state]: [
            [/\s+/, ""],
            ...attributeRules(`@qualified_${state}_attrs`),
            [
              /(\/)(>)/,
              [
                { token: "tag", bracket: "@close" },
                { token: "delimiter.end", bracket: "@close", next: "@pop" },
              ],
            ],
            [/\?>/, { token: "delimiter.end", bracket: "@close", next: "@pop" }],
            [/>/, { token: "delimiter.end", bracket: "@close", next: "@pop" }],
          ],
        };
      })
    ),
    // special attributes
    value: [
      [/([^"$]*)(\$\()/, ["attribute.value", { token: "delimiter.start", bracket: "@open", next: "@subst" }]],
      [/(false|true)(")/, ["error-token", { token: "attribute.value", bracket: "@close", next: "@pop" }]],
      [/([^"]*)(")/, ["attribute.value", { token: "attribute.value", bracket: "@close", next: "@pop" }]],
    ],
    value_sq: [
      [/([^'$]*)(\$\()/, ["attribute.value", { token: "delimiter.start", bracket: "@open", next: "@substSq" }]],
      [/([^']*)(')/, ["attribute.value", { token: "attribute.value", bracket: "@close", next: "@pop" }]],
    ],
    cdata: [
      [/[^\]]+/, ""],
      [/\]\]>/, { token: "delimiter.cdata", bracket: "@close", next: "@pop" }],
      [/\]/, ""],
    ],
    whitespace: [
      [/\s+/, ""],
      [/<!--/, { token: "comment", bracket: "@open", next: "@comment" }],
    ],

    ...substStates("", '"'),
    ...substStates("Sq", "'"),

    comment: [
      [/[^<-]+/, "comment.content"],
      [/-->|--!>/, { token: "comment", bracket: "@close", next: "@pop" }],
      [/<!--/, "comment.content.invalid"],
      [/[<-]/, "comment.content"],
    ],
  },
};
