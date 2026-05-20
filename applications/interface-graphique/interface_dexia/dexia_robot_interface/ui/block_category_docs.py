"""Documentation par catégorie — alignée sur le manuel type Niryo Studio (annexe blocs), libellés DeXia."""

from __future__ import annotations

# HTML affiché dans le panneau « Documentation » (QTextBrowser) selon la catégorie sélectionnée.
# Contenu dérivé de « Niryo Studio User Manual » (v4.1.1), section blocs Blockly ; références robot → DeXia.

_CATEGORY_DOCS_HTML: dict[str, str] = {
    "logic": """
<h3>Logic</h3>
<p><b>If/Else</b> — If the first value is true, runs the first block of statements. Otherwise, if the second value is true, runs the second block. If none is true, runs the last block.</p>
<p><b>Mathematical comparison</b> — Compares two values with [=, ≠, &lt;, ≤, &gt;, ≥]. Returns true if the comparison holds.</p>
<p><b>Logical comparison</b> — Compares two values with [and / or].</p>
<p><b>Not</b> — Returns true if the input is false, and false if the input is true.</p>
<p><b>True / False</b> — Returns either true or false.</p>
<p><b>Null</b> — Returns null.</p>
<p><b>Test</b> — If the condition is true, returns the “if true” value; otherwise the “if false” value.</p>
<p><b>Try / Except</b> — On “Try”, the robot attempts the action a number of times. On failure, choose <b>CONTINUE</b> or <b>STOP</b>. Otherwise execution continues with the next block.</p>
""",
    "loops": """
<h3>Loops</h3>
<p><b>Time loop</b> — Runs one or more statements multiple times.</p>
<p><b>While loop</b> — While a value is true, runs the inner statements.</p>
<p><b>For loop</b> — Loop variable from a start number to an end number with a step; runs the nested blocks.</p>
<p><b>For each item in list</b> — For each item, sets variable “v” and runs the statements.</p>
<p><b>Break</b> — Exits the containing loop (must be inside a loop).</p>
""",
    "math": """
<h3>Math</h3>
<p><b>Set number</b> — Sets a numeric value.</p>
<p><b>Mathematical operation</b> — [+, −, ×, ÷, ^] on two numbers.</p>
<p><b>Check operation</b> — Tests if a number is even, odd, prime, whole, positive, negative, or divisible.</p>
<p><b>Round</b> — Rounds up or down.</p>
<p><b>Mathematical list operations</b> — On a list: sum, min, max, average, median, modes, standard deviation, random item.</p>
<p><b>Division remainder</b> — Remainder of division of two numbers.</p>
<p><b>Constrain</b> — Clamps a number between limits (inclusive).</p>
<p><b>Random integer</b> — Random integer between two limits (inclusive).</p>
""",
    "lists": """
<h3>Lists</h3>
<p><b>Create list</b> — Creates an empty list.</p>
<p><b>Create list with items</b> — Creates a list with a given number of items.</p>
<p><b>Create list with one item</b> — Repeats one value a given number of times.</p>
<p><b>List length</b> — Length of the list.</p>
<p><b>Is list empty</b> — True if empty.</p>
<p><b>Item index finder</b> — Index of first or last occurrence; 0 if not found.</p>
<p><b>Get item</b> — Get / get and remove / remove at index (#1 = first item).</p>
<p><b>Set item at index</b> — Set or insert at index.</p>
<p><b>Copy list portion</b> — Copy of a portion of a list.</p>
<p><b>Sort list</b> — Sort numeric / alphabetic (optionally ignore case), ascending or descending, copy of the list.</p>
""",
    "variables": """
<h3>Variables</h3>
<p><b>Create variable</b> — Creates a variable by name.</p>
<p><b>Set variable</b> — Sets the variable to the input value.</p>
<p><b>Change variable</b> — Modifies the variable by the input (e.g. increment).</p>
<p><b>Get variable</b> — Returns the variable value.</p>
""",
    "functions": """
<h3>Functions</h3>
<p><b>Create function (no output)</b> — Function with optional input arguments.</p>
<p><b>Create function (with output)</b> — Function with return value and optional arguments.</p>
<p><b>Function return</b> — Ends the function and returns a value (must be inside a function).</p>
<p><b>Call function</b> — Runs the function.</p>
""",
    "utility": """
<h3>Utility</h3>
<p><b>Wait time</b> — Pauses the program for a duration.</p>
<p><b>Comment</b> — Annotates the program; not executed. (Avoid special accents in comments if exporting to legacy formats.)</p>
<p><b>Break point</b> — Pauses execution; press Play to resume.</p>
""",
    "arm": """
<h3>Arm</h3>
<p><b>Learning mode</b> — Activates / deactivates learning (free motion) so the arm can be guided by hand when safe.</p>
<p><b>Set arm speed</b> — Sets motion speed limit for the arm.</p>
""",
    "movement": """
<h3>Movement</h3>
<p><b>Joints</b> — Builds a pose from joint values.</p>
<p><b>Move joints</b> — Moves the robot using a Joints block.</p>
<p><b>Saved pose</b> — Pose from a position saved on the robot.</p>
<p><b>Pose</b> — End-effector pose from Cartesian coordinates.</p>
<p><b>Move pose</b> — Move using a Pose block: Standard (point-to-point), Linear, or Try linear (fallback to Standard if linear fails).</p>
<p><b>Shift</b> — Shifts pose along x / y / z / roll / pitch / yaw (Standard, Linear, or Try linear).</p>
<p><b>Pick from pose / Place from pose</b> — Move TCP to pose and activate or deactivate the tool.</p>
<p><b>Move trajectory</b> — Passes through a list of goals with distance smoothing (blend radius around each goal).</p>
""",
    "io": """
<h3>I/O</h3>
<p><b>Get I/O</b> — Pin number reference.</p>
<p><b>Set I/O mode</b> — Input or output.</p>
<p><b>Set output state</b> — High or low.</p>
<p><b>Get input state</b> — Reads input.</p>
<p><b>State</b> — High or low constant.</p>
<p><b>Set Switch state</b> — Sets 12 V switch high or low.</p>
""",
    "io_ned2": """
<h3>Extended I/O</h3>
<p>Analog and digital I/O (when supported by hardware):</p>
<p><b>Get Analog / Digital I/O</b> — Select pin.</p>
<p><b>Get Analog / Digital value</b> — Read value.</p>
<p><b>Set Analog / Digital value</b> — Write value.</p>
<p><b>End effector</b> — Button press types, custom timeouts, wait for press, etc.</p>
""",
    "tool": """
<h3>Tool</h3>
<p><b>Scan tool</b> — Detects and updates the current tool.</p>
<p><b>Grasp / Release</b> — Activates / deactivates gripper or vacuum.</p>
<p><b>Open / Close gripper</b> — At a set speed.</p>
<p><b>Pull air / Push air</b> — Vacuum pump control.</p>
<p><b>Electromagnet</b> — Setup pin, activate / deactivate power.</p>
<p><b>Activate / Deactivate TCP</b> — Use user TCP vs. default tool tip.</p>
<p><b>Set TCP</b> — Sets the tool center point frame.</p>
""",
    "frames": """
<h3>Frames</h3>
<p>User and workspace frames used with poses and vision: base, tool, and saved observation frames. Combine with <b>Movement</b> and <b>Vision</b> blocks to express targets in the right frame.</p>
""",
    "vision": """
<h3>Vision</h3>
<p>Vision templates and blocks (pick from observation, workspace, color/shape filters, etc.). Full block reference is in the DeXia Vision / camera documentation.</p>
<p>Typical flow: observation pose → detect object → pick or place in workspace.</p>
""",
    "conveyor": """
<h3>Conveyor</h3>
<p>Control conveyor speed, direction, and synchronization with the arm. Detailed parameters are in the DeXia conveyor documentation.</p>
""",
    "light_sound": """
<h3>Light — Sound</h3>
<p><b>Sound</b> (when hardware supports it): volume, play / stop, partial playback, blocking option.</p>
<p><b>Light / LED</b>: solid, chase, flashing, wipe, rainbow, rainbow cycle, chase, go up / go down, per-LED color, etc.; optional wait until animation ends.</p>
""",
}


def category_documentation_html(category_key: str) -> str:
    """Retourne le fragment HTML pour une clé de catégorie (voir CATEGORIES dans block_programming)."""
    base = _CATEGORY_DOCS_HTML.get(category_key)
    if base is None:
        return "<p><i>No documentation for this category.</i></p>"
    return (
        '<div style="font-family: Segoe UI, Roboto, sans-serif; font-size:12px; color:#222;">'
        + base
        + "<p style='color:#666;font-size:11px;margin-top:8px;'>"
        "<i>DeXia Robotics Interface — block reference (aligned with studio manual structure).</i>"
        "</p></div>"
    )
