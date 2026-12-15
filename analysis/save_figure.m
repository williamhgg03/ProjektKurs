function save_figure(fig, folder, name)
%SAVE_FIGURE Write a figure as a vector PDF (for LaTeX) and a PNG.
if ~isfolder(folder)
    mkdir(folder);
end
exportgraphics(fig, fullfile(folder, name + ".pdf"), 'ContentType', 'vector');
exportgraphics(fig, fullfile(folder, name + ".png"), 'Resolution', 200);
end
