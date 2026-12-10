ROMI LAB REFERENCES

Open tns/00_INDEX.tns first for the topic map and system connections.
The tns folder has one native TI-Nspire Notes document per root .py file.
Each document is a scrollable Notes page, not an executable program.
Romi_Lab_References.zip contains all 26 documents for convenient transfer.
Extract the archive before transferring .tns files with your TI software.

Content keeps fundamental equations, state transitions and connections.
Concrete Python examples preserve buffer allocation, memoryview, struct
packing/unpacking, timer configuration, callback registration, interrupt
mask exchange and bit operations. Runtime validation, debug output and
timeout machinery are omitted. Source placeholders remain labeled.

The text folder contains readable copies for review and editing.
reference.txt is the editable master; @@ lines separate documents.
Rebuild with: python lab_reference/build_references.py
Original robot Python files were not changed.

Verification: every root .py has a matching .tns; source XML parses;
each output has a TI document header and expected archive entries.
The files were generated with Luna, not made by renaming text files.
Visual rendering and opening on calculator hardware remain unverified.
No TI-Nspire viewer was installed in the available environment.

Converter: Luna v0.3a Windows package from:
https://www.ticalc.org/pub/unix/luna.zip
Upstream project and format conversion documentation:
https://github.com/ndless-nspire/Luna
Notes XML structure reference:
https://github.com/Kiritiop/ti-nspire-tns-converter-python-claude-skill

The bundled converter is a build tool, not part of the calculator notes.
