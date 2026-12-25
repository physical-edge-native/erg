"""The generated model's revision mark (Issue #181).

gauss's control effect study runs on models/quadruped.xml at a pinned erg commit, so every change to the generated
model must be deliberate and visible. Pass criteria:
- the content hash of the generated MJCF is the one recorded here for design.MODEL_REVISION: a change to the model
  without a new revision (and a new line in MODEL_HASHES) fails;
- both committed model files name the revision and their own content hash in their header.
"""

from erg import design, robot, urdf

# revision -> content hash of the generated MJCF (the lines after its header). Add a line when you raise
# design.MODEL_REVISION, and ask the coordinator to tell gauss.
MODEL_HASHES = {
    2: "60cb6638460b1869",  # with the battery holders of PR #178 (body 1.326 kg)
    3: "9646aa814ac69898",  # the fuse and relay under the floor in a colliding holder (#122; body 1.328 kg)
}


def test_revision_matches_the_content():
    body = design.mjcf().split("\n", 1)[1]
    assert design.MODEL_REVISION in MODEL_HASHES, "raise design.MODEL_REVISION and record its hash here"
    assert design.content_hash(body) == MODEL_HASHES[design.MODEL_REVISION], (
        "the generated model changed: raise design.MODEL_REVISION, record the new hash in MODEL_HASHES, and tell gauss")


def test_files_name_the_revision_and_hash():
    xml = robot.MODEL_PATH.read_text(encoding="utf-8").replace("\r\n", "\n")
    header, body = xml.split("\n", 1)
    assert f"Model revision {design.MODEL_REVISION}, sha256 {design.content_hash(body)}" in header
    text = urdf.URDF_PATH.read_text(encoding="utf-8").replace("\r\n", "\n")
    robot_element = text[text.index("<robot "):]
    assert f"Model revision {design.MODEL_REVISION}, sha256 {design.content_hash(robot_element)}" in text
