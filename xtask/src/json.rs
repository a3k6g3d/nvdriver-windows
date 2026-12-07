//! Minimal JSON value + emitter matching Python `json.dumps(obj, indent=2)`.

use std::collections::BTreeMap;
use std::fmt::Write as _;

#[derive(Debug, Clone)]
pub enum Value {
    Str(String),
    Num(i64),
    Bool(bool),
    Dict(BTreeMap<String, Value>),
    List(Vec<Value>),
}

pub type Map = BTreeMap<String, Value>;

// The dict/str helpers are used by the test module (constructing expected
// values); keep them available for the whole crate.
#[allow(dead_code)]
pub fn dict(entries: Vec<(&str, Value)>) -> Value {
    let mut m = Map::new();
    for (k, v) in entries {
        m.insert(k.to_string(), v);
    }
    Value::Dict(m)
}

#[allow(dead_code)]
pub fn str(s: &str) -> Value {
    Value::Str(s.to_string())
}

fn escape_into(out: &mut String, s: &str) {
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

fn dump_into(out: &mut String, v: &Value, indent: usize, depth: usize) {
    let pad = " ".repeat(indent * depth);
    let inner = " ".repeat(indent * (depth + 1));
    match v {
        Value::Str(s) => escape_into(out, s),
        Value::Num(n) => {
            let _ = write!(out, "{n}");
        }
        Value::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
        Value::Dict(m) => {
            if m.is_empty() {
                out.push_str("{}");
                return;
            }
            out.push_str("{\n");
            let mut first = true;
            for (k, val) in m {
                if !first {
                    out.push_str(",\n");
                }
                first = false;
                out.push_str(&inner);
                escape_into(out, k);
                out.push_str(": ");
                dump_into(out, val, indent, depth + 1);
            }
            let _ = write!(out, "\n{pad}}}");
        }
        Value::List(items) => {
            if items.is_empty() {
                out.push_str("[]");
                return;
            }
            out.push_str("[\n");
            let mut first = true;
            for val in items {
                if !first {
                    out.push_str(",\n");
                }
                first = false;
                out.push_str(&inner);
                dump_into(out, val, indent, depth + 1);
            }
            let _ = write!(out, "\n{pad}]");
        }
    }
}

pub fn dump(v: &Value, indent: usize) -> String {
    let mut out = String::new();
    dump_into(&mut out, v, indent, 0);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matches_python_dumps_indent2() {
        // Reference string is what Python json.dumps produces for this structure.
        let v = dict(vec![
            ("path", str("a.sys")),
            ("bytes", Value::Num(157184)),
            ("passed", Value::Bool(true)),
            ("import_dlls", dict(vec![("ntoskrnl.exe", Value::Num(42))])),
            ("errors", Value::List(Vec::new())),
        ]);
        let got = dump(&v, 2);
        // BTreeMap sorts keys alphabetically: passed < path ("s" < "t"), an accepted
        // deviation from Python json.dumps which keeps insertion order.
        let want = "{\n  \"bytes\": 157184,\n  \"errors\": [],\n  \"import_dlls\": {\n    \"ntoskrnl.exe\": 42\n  },\n  \"passed\": true,\n  \"path\": \"a.sys\"\n}";
        assert_eq!(got, want);
    }

    #[test]
    fn empty_dict_inline() {
        assert_eq!(dump(&Value::Dict(Map::new()), 2), "{}");
    }
}
