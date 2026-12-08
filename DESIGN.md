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

## Overview

**Creative North Star: "The Chart Table"**

The ground station is a working chart table on a sunny shore: a white sheet, ruled with thin lines, a nautical chart laid on the left and the instruments read off along the right. It is a ground control station rather than a dashboard. One toolbar across the top always shows the link, the mode and the SAFE button at its right end, and three tabs (Boat, Plan, System) give the three jobs their own views. Boat and Plan share one map canvas, with the command list floating over its top right, and one 392px side panel that scrolls on its own; the Boat and Control sections appear on several tabs, cloned from one template each. System is a ruled sheet of the boat's status, control and sensors, then history beside the GPS track on the same satellite imagery as the map, then the raw packet.

Density is high and calm. Everything sits flat on white and is separated by 1px hairlines, never boxed. Colour is reserved for meaning: ALANv orange for wayfinding and the boat itself, purple for what the operator wants (desired heading, the primary action), red for SAFE alone, and green, amber and red state words. The day palette is the only palette; the team chose a single light theme for reading in direct sun, with no dark mode and no toggle.

The system rejects the card dashboard it replaced: no tiles, no pill badges, no rounded containers, no grid of equal bordered boxes.

**Key Characteristics:**
- Flat white surfaces ruled by 1px hairlines; no cards, no pills, corners 2px or less.
- One toolbar, three tabs, one shared map with a nautical-chart neatline, one scrolling side panel.
- Orange uppercase section titles at the meta size; no other kind of heading in the panel.
- A state is a coloured word behind an 8px square.
- Saira everywhere with tabular figures; the stencil cut only for the wordmark; monospace only in the raw packet dump.
- Light day palette only, tuned so text holds 4.5:1 in sun.

## Colors

A white sheet with grey ink, one orange for wayfinding, one purple for intent, and red kept for SAFE.

### Primary
- **ALANv Orange** (brand-orange): the "ALANv" wordmark, the 3px active-tab underline, every section title, and the boat (hull outline, heading pointer, servo fills, the boat's line in charts). It is the deepest orange that still reads at 4.5:1 on the mist panel.

### Secondary
- **Intent Purple** (desired-purple): what the operator asked for. The desired-heading bug on the compass and wind dial, the desired-heading line in charts, waypoint numbers, the selected waypoint row tint, the route-upload bar, the drift bar, the primary button ("Send route + AUTO"), the focus ring, form accent colour and text selection.

### Tertiary
- **SAFE Red** (safe-red): the SAFE button, and the fail state word. Nothing decorative is ever red.

### State and instrument colours
- **State Green** (state-ok): ok state words, the AUTO mode word, battery cells.
- **State Amber** (state-warn): warn state words, stale age, queued commands.
- **Wind Teal** (wind-teal): the apparent-wind arrow and chart line.
- **Sail Green** (sail-green): the sail on the dial and attitude view, and the sail servo fill. It shares the state-green value.
- **Chart Water** (chart-water), **Chart Sky** (chart-sky) and **Hull Cream** (hull-cream): the instrument illustrations (dial face, horizon, hull fill) and the map background while tiles load.

### Neutral
- **Panel White** (panel-white): the page, the toolbar, the side panel, every control fill.
- **Panel Mist** (panel-mist): hover fills, empty bar tracks, the compass face.
- **Hairline** (hairline): every rule between sections, toolbar edge and panel edge, and the 1px inset outline on tracks and bars.
- **Field Edge** (field-edge): the border of every control and of the map tool group, at 3:1 against white; the no-go zone tint.
- **Ink** (ink), **Ink Dim** (ink-dim), **Ink Faint** (ink-faint): values, labels, and scale captions respectively.

### Map overlay
Drawn on the canvas over dark satellite imagery, so it is tuned for a dark ground, not the page: **Overlay Boat** (overlay-boat, the boat lifted from ALANv orange with a dark outline), **Overlay Desired** (overlay-desired, the draft route), **Overlay Active** (overlay-active, the boat's active route and corridor), **Overlay Text** (overlay-text, labels on dark plates) and **Map Empty** (map-empty, where no tile is cached). Amber corridor warning bands use `rgba(210,153,34,…)`.

### Named Rules
**The Three Voices Rule.** Orange says where you are and which thing is the boat. Purple says what the operator wants. Red says SAFE. No colour borrows another's job.

**The Never-By-Hue-Alone Rule.** Every state carries a word (and its square, its mark or its text) so it still reads when glare washes out hue.

## Typography

**Display Font:** Saira Stencil One (wordmark only)
**Body Font:** Saira variable 100–900 (with system-ui, sans-serif), self-hosted for offline use
**Label/Mono Font:** ui-monospace stack, only for the raw packet dump

**Character:** A squared, slightly technical sans that reads like instrument lettering, with the stencil cut on the wordmark like lettering on a hull. Tabular figures throughout so live numbers do not jitter.

### Hierarchy
- **Display** (400, 1.5rem, 1): the "ALANv" wordmark in orange. Nowhere else.
- **Headline** (700, 1.625rem, 1.15): the headline readouts (mode, heading / target, battery volts, encoder and wind angles).
- **Value** (700, 1.125rem): emphasised numbers such as the command counts.
- **Title** (600, 1rem, 0.02em): the three toolbar tabs.
- **Body** (400, 0.875rem, 1.4): labels, values, controls. Key-value rows put the label in ink-dim and the value right-aligned at weight 500.
- **Label** (700, 0.75rem, 0.14em, uppercase): section titles, in orange.
- **State** (700, 0.75rem, 0.06em, uppercase text): state words.
- **Meta** (400, 0.75rem): captions, scales, logs, notes. 12px is the floor for reading in sun.

### Named Rules
**The 12px Floor Rule.** Nothing on the page is set smaller than 0.75rem. Only the map's imagery credit, drawn on the canvas, goes below it.

**The One Face Rule.** Saira sets everything. The stencil cut is the wordmark; monospace is the raw packet. No third family.

## Layout

The shell is a full-height grid: a toolbar (min 50px, wraps on narrow widths), then the open view filling the rest of the window with nothing scrolling the page itself. Boat and Plan are a two-column grid, the map taking the remaining width and a fixed 392px side panel on the right with its own scroll; while more content sits below, the panel's bottom 40px fades out. System scrolls as one sheet: a flex-wrapping row of sensor sections (each grows from 250px, the LoRa section from 500px) ruled on their right and bottom edges so rows always fill, then a 2:1 grid of history charts and GPS track, then the raw packet.

Sections pad 12px 16px 14px and end on a hairline. Inside, spacing steps through 2, 4, 6, 8, 12, 16 and 20px; button grids use 4px gaps, rows 6px, column groups 12px.

At 1100px and below the page scrolls normally, the toolbar sticks to the top, the map takes 60vh (min 360px) above the panel, and the panel's sections lay out two across. At 760px and below they stack in one column and the port controls wrap.

## Elevation & Depth

The system is flat. Surfaces sit on one white plane and are separated by hairlines, not shadows. Depth appears only where something floats over the map imagery or flashes for a moment.

### Shadow Vocabulary
- **Map float** (`box-shadow: 0 2px 6px rgba(13, 17, 23, .3)`): the map tool group, so it lifts off the satellite imagery.
- **Track inset** (`box-shadow: inset 0 0 0 1px var(--line)`): the outline of servo tracks, battery cells and upload bars; it reads as a hairline, not a shadow.
- **Live mode ring** (`box-shadow: inset 0 0 0 1px var(--text)`): doubles the border of the pressed mode button.
- **SAFE flash** (`box-shadow: 0 0 0 3px var(--text)`): a brief ring when SAFE fires.

### Named Rules
**The Flat Sheet Rule.** On the page itself nothing casts a shadow. The only soft shadows belong to the two panels floating over the map: the tools and the command list.

## Shapes

Corners are square or nearly so: 2px on controls (buttons, selects, inputs), 0 on tabs, the map tool group and every section, bar and track. Borders are 1px: hairline grey between sections, field grey on controls. The one heavy stroke is the 3px orange underline under the active tab. The map is framed by a 6px nautical-chart neatline, alternating ink and white bars at a latitude/longitude minute interval chosen so each bar is at least 24px, with a 1px ink rule inside.

## Components

### Buttons
Plain and square, white with a field-grey edge, so a command looks like a control rather than a decoration.
- **Shape:** nearly square (2px), 30px minimum height.
- **Default:** white fill, ink text, 1px field-grey border; hover fills with mist.
- **Primary:** purple fill and border, white 600 text; hover darkens the purple 16% toward black. One per view ("Send route + AUTO").
- **SAFE:** red fill, white 800 text tracked 0.12em, 34px high, with an outlined Esc key hint; hover darkens 18%. It sits at the toolbar's right end so it reaches the boat from every view, and again full width (40px) under the mode buttons on Boat.
- **Manual command buttons:** a 3-across grid, bold label with its key hint below at meta size; a sent command flashes orange.
- **Icon button:** an inline SVG stroke icon, 16px (rescan ports).

### Mode buttons
A two-across grid of plain buttons. The live mode is marked with three cues together: a dark ink ring (border plus 1px inset), bold text, and a check mark drawn in CSS before the label. Never by colour alone.

### State words
A coloured uppercase word behind a solid 8px square of the same colour: ok green, warn amber, fail red, idle dim. Used for link state, sensor health, staleness, queue counts and route sync. Empty states hide.

### Section (the panel unit)
No box: 12px 16px 14px padding, a 1px hairline below, an orange uppercase title. A section head may carry a state word or meta note on the right, baseline-aligned.

### Key-value rows
Two (or three) column grids: dim label left, value right-aligned at 500. Columns of figures align through tabular numerals.

### Inputs / Fields
- **Style:** white fill, 1px field-grey border, 2px corners; number fields 62px wide, 26px high, native spinners removed (arrow keys still step).
- **Focus:** a 2px purple outline offset 2px, the same ring every focusable element uses.

### Navigation
Three tabs in the toolbar at the title size, weight 600, ink-dim. Hover fills mist and darkens the text; the selected tab turns ink with a 3px orange underline that sits on the toolbar's bottom hairline.

### Map tools
A floating white strip top-left on the map: controls joined edge to edge, divided by hairlines, square corners, field-grey border and the soft map shadow.

### Command list
The command queue floats top-right on the map on Boat and Plan, 360px wide, with the same white fill, field-grey border and soft shadow as the map tools. Its title row is a disclosure (orange section title, the queued count as a state word, a CSS-drawn chevron) so it folds away from the map. It drops below the map tools when the map is too narrow for both.

### Chart neatline (signature)
The map is framed like a paper chart: a 6px border of alternating ink and white bars, one bar per latitude (sides) or longitude (top and bottom) interval, inside a 1px ink rule. The bottom-left scale reads the bar interval in arc-minutes. North sits in a small dark plate bottom-right, above the imagery credit, because the command list holds the top right.

### Instruments
Wind & Sail dial, compass rose and the astern attitude view are inline SVG drawn from the palette tokens: water and sky fills, hull cream with an orange outline, green sail, teal wind arrow, purple desired-heading bug. Tracks are 16px mist bars with a hairline outline and a centre tick.

## Do's and Don'ts

### Do:
- **Do** separate content with 1px hairlines and section padding, never with boxes.
- **Do** title each section in orange uppercase at the meta size (0.75rem, 700, 0.14em).
- **Do** show every state as a coloured word behind an 8px square.
- **Do** mark the live choice with ring, weight and a drawn check together.
- **Do** keep orange for wayfinding and the boat, purple for desired heading and the primary action, red for SAFE only.
- **Do** set every number in Saira with tabular figures, at 0.75rem or larger.
- **Do** keep the light day palette as the only palette.
- **Do** frame the map with the chart neatline.

### Don't:
- **Don't** use cards, tiles or pill badges; that is the dashboard this replaced.
- **Don't** round anything past 2px.
- **Don't** use red for anything but SAFE and the fail state.
- **Don't** signal state by colour alone.
- **Don't** add a dark mode or theme toggle.
- **Don't** use monospace outside the raw packet dump, or the stencil cut outside the wordmark.
- **Don't** give the page soft shadows; the map tools and the command list are the only floating elements.
