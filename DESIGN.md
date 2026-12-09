---
name: ALANv Ground Station
description: A white, hairline-ruled ground control station for sailing an autonomous boat over a lossy LoRa link.
colors:
  brand-orange: "#b54f00"
  desired-purple: "#6a3dc2"
  safe-red: "#c0151b"
  state-ok: "#11702c"
  state-warn: "#875800"
  wind-teal: "#00758a"
  sail-green: "#11702c"
  panel-white: "#ffffff"
  panel-mist: "#f2f4f7"
  hairline: "#c9d0d7"
  field-edge: "#6b7580"
  ink: "#0d1117"
  ink-dim: "#3b444e"
  ink-faint: "#545e69"
  chart-water: "#d2e5f1"
  chart-sky: "#eef5fa"
  hull-cream: "#f5e6db"
  overlay-boat: "#ff7a1a"
  overlay-desired: "#bc8cff"
  overlay-active: "#3fb950"
  overlay-text: "#e6edf3"
  map-empty: "#0f2a3f"
typography:
  display:
    fontFamily: "Saira Stencil One, Saira, system-ui, sans-serif"
    fontSize: "1.5rem"
    fontWeight: 400
    lineHeight: 1
  headline:
    fontFamily: "Saira, system-ui, sans-serif"
    fontSize: "1.625rem"
    fontWeight: 700
    lineHeight: 1.15
    fontFeature: "tnum"
  value:
    fontFamily: "Saira, system-ui, sans-serif"
    fontSize: "1.125rem"
    fontWeight: 700
    lineHeight: 1.4
    fontFeature: "tnum"
  title:
    fontFamily: "Saira, system-ui, sans-serif"
    fontSize: "1rem"
    fontWeight: 600
    lineHeight: 1.4
    letterSpacing: "0.02em"
  body:
    fontFamily: "Saira, system-ui, sans-serif"
    fontSize: "0.875rem"
    fontWeight: 400
    lineHeight: 1.4
    fontFeature: "tnum"
  label:
    fontFamily: "Saira, system-ui, sans-serif"
    fontSize: "0.75rem"
    fontWeight: 700
    lineHeight: 1.4
    letterSpacing: "0.14em"
  state:
    fontFamily: "Saira, system-ui, sans-serif"
    fontSize: "0.75rem"
    fontWeight: 700
    lineHeight: 1.4
    letterSpacing: "0.06em"
  meta:
    fontFamily: "Saira, system-ui, sans-serif"
    fontSize: "0.75rem"
    fontWeight: 400
    lineHeight: 1.4
    fontFeature: "tnum"
  mono:
    fontFamily: "ui-monospace, SFMono-Regular, Menlo, Consolas, monospace"
    fontSize: "0.75rem"
    fontWeight: 400
    lineHeight: 1.4
rounded:
  none: "0px"
  control: "2px"
spacing:
  xxs: "2px"
  xs: "4px"
  sm: "6px"
  md: "8px"
  lg: "12px"
  xl: "16px"
  xxl: "20px"
  side-panel: "392px"
  toolbar: "50px"
components:
  button:
    backgroundColor: "{colors.panel-white}"
    textColor: "{colors.ink}"
    typography: "{typography.body}"
    rounded: "{rounded.control}"
    padding: "4px 10px"
    height: "30px"
  button-hover:
    backgroundColor: "{colors.panel-mist}"
  button-primary:
    backgroundColor: "{colors.desired-purple}"
    textColor: "{colors.panel-white}"
    rounded: "{rounded.control}"
    padding: "4px 10px"
    height: "30px"
  button-safe:
    backgroundColor: "{colors.safe-red}"
    textColor: "{colors.panel-white}"
    rounded: "{rounded.control}"
    padding: "4px 14px"
    height: "34px"
  tab:
    textColor: "{colors.ink-dim}"
    typography: "{typography.title}"
    rounded: "{rounded.none}"
    padding: "3px 16px 0"
  tab-hover:
    backgroundColor: "{colors.panel-mist}"
    textColor: "{colors.ink}"
  tab-active:
    textColor: "{colors.ink}"
  input:
    backgroundColor: "{colors.panel-white}"
    textColor: "{colors.ink}"
    rounded: "{rounded.control}"
    padding: "4px 10px"
    height: "30px"
  input-number:
    padding: "2px 5px"
    width: "62px"
    height: "26px"
  section-title:
    textColor: "{colors.brand-orange}"
    typography: "{typography.label}"
  state-word:
    typography: "{typography.state}"
  map-tools:
    backgroundColor: "{colors.panel-white}"
    rounded: "{rounded.none}"
    padding: "4px 12px"
    height: "32px"
  side-panel:
    backgroundColor: "{colors.panel-white}"
    width: "{spacing.side-panel}"
---

# Design System: ALANv Ground Station

<!-- impeccable:design-map -->
Name: ALANv Ground Station
Colors: primary: brand-orange #b54f00; secondary: desired-purple #6a3dc2; tertiary: safe-red #c0151b; neutral: panel-white #ffffff; tertiary: state-ok #11702c; tertiary: state-warn #875800 (+16 more in the sidecar)
Fonts: Saira Stencil One (display); Saira (headline, value, title, body, label, state, meta); ui-monospace (mono)
Spacing: xxs 2px, xs 4px, sm 6px, md 8px, lg 12px, xl 16px, xxl 20px, side-panel 392px, toolbar 50px
Radius: none 0px, control 2px
North Star: "The Chart Table"
Rules:
- The Three Voices Rule. Orange says where you are and which thing is the boat.
- The Never-By-Hue-Alone Rule. Every state carries a word (and its square, its mark or its text) so it still reads when glare washes out hue.
- The 12px Floor Rule. Nothing on the page is set smaller than 0.75rem.
- The One Face Rule. Saira sets everything.
- The Flat Sheet Rule. On the page itself nothing casts a shadow.
Elevation:
- Map float: 0 2px 6px rgba(13, 17, 23, .3)
- Track inset: inset 0 0 0 1px var(--line)
- Live mode ring: inset 0 0 0 1px var(--text)
- SAFE flash: 0 0 0 3px var(--text)
Don't:
- Don't use cards, tiles or pill badges; that is the dashboard this replaced.
- Don't round anything past 2px.
- Don't use red for anything but SAFE and the fail state.
- Don't signal state by colour alone.
- Don't add a dark mode or theme toggle.
- Don't use monospace outside the raw packet dump, or the stencil cut outside the wordmark.
- Don't give the page soft shadows; the map tools and the command list are the only floating elements.
Do:
- Do separate content with 1px hairlines and section padding, never with boxes.
- Do title each section in orange uppercase at the meta size (0.75rem, 700, 0.14em).
- Do show every state as a coloured word behind an 8px square.
- Do mark the live choice with ring, weight and a drawn check together.
- Do keep orange for wayfinding and the boat, purple for desired heading and the primary action, red for SAFE only.
- Do set every number in Saira with tabular figures, at 0.75rem or larger.
- Do keep the light day palette as the only palette.
- Do frame the map with the chart neatline.
Full: .impeccable/design-full.md (read a section when you need its detail)
