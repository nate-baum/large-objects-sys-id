% Backward-compatible entry point for the wheelbarrow TikZ exporter.
script_dir = fileparts(mfilename('fullpath'));
run(fullfile(script_dir, 'tikz', 'export_results_for_tikz.m'));
