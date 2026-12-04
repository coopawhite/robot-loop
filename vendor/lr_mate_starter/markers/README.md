# Marker images

These match the layout the robot kit uses: ArUco dictionary DICT_4X4_50, 25 mm markers.

| File | What it is |
|---|---|
| `target_sheet_A3_420x297mm.png` | The A3 sheet: ids 0 to 23, 6 x 4 grid, 65 mm pitch, first centre 47.5 mm from the left and 51 mm from the top. 10 pixels per mm |
| `tool_marker_id49_35mm.png` | The tool marker: id 49, 25 mm black square on a 35 mm white plate. 20 pixels per mm |

Use these for testing vision code and in simulators. **For the real cell, print the kit's own PDFs** (`print/target_sheet_A3.pdf` and `print/tool_marker_A4.pdf` on Alastair's laptop) at 100 % and check a black square measures 25 mm.
