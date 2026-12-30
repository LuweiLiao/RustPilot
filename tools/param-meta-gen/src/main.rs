#![forbid(unsafe_code)]

//! `param-meta-gen`: 从 `rp-params::PARAM_TABLE` 自动生成 Mission Planner / QGC 可用的 `apm.pdef.xml`。

use std::collections::BTreeMap;
use std::env;
use std::fs;
use std::path::Path;

use rp_params::{ParamMeta, PARAM_TABLE};

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

fn render_apm_pdef_xml() -> String {
    let mut groups: BTreeMap<&str, Vec<&ParamMeta>> = BTreeMap::new();
    for meta in PARAM_TABLE {
        groups.entry(meta.group).or_default().push(meta);
    }

    let mut xml = String::from("<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<paramfile>\n  <vehicles>\n    <parameters name=\"RustPilot\">\n");
    for (group, items) in groups {
        xml.push_str(&format!("      <!-- Group: {group} -->\n"));
        for p in items {
            xml.push_str(&format!(
                "      <param name=\"{}\" humanName=\"{}\" documentation=\"{}\">\n",
                xml_escape(p.ap_name),
                xml_escape(p.ap_name),
                xml_escape(p.description),
            ));
            xml.push_str(&format!(
                "        <field name=\"Range\">{} {}</field>\n",
                p.min, p.max
            ));
            if !p.ap_units.is_empty() {
                xml.push_str(&format!(
                    "        <field name=\"Units\">{}</field>\n",
                    xml_escape(p.ap_units)
                ));
            }
            xml.push_str("      </param>\n");
        }
    }
    xml.push_str("    </parameters>\n  </vehicles>\n</paramfile>\n");
    xml
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let mut out_path = String::from("target/apm.pdef.xml");
    let mut i = 1;
    while i < args.len() {
        if args[i] == "--out" && i + 1 < args.len() {
            out_path = args[i + 1].clone();
            i += 2;
        } else {
            i += 1;
        }
    }
    let xml = render_apm_pdef_xml();
    if let Some(parent) = Path::new(&out_path).parent() {
        let _ = fs::create_dir_all(parent);
    }
    fs::write(&out_path, &xml).expect("failed to write apm.pdef.xml");
    println!(
        "[param-meta-gen] Generated {} ({} params, {} bytes)",
        out_path,
        PARAM_TABLE.len(),
        xml.len()
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn xml_contains_wpnav_and_scr_params() {
        let xml = render_apm_pdef_xml();
        assert!(xml.contains("WPNAV_SPEED"));
        assert!(xml.contains("SCR_VM_I_COUNT"));
        assert!(xml.contains("ALLOC_MODE"));
    }
}
