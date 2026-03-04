function main_validate_chassis_sec4_2()
%% =======================================================================
%  Sec.4.2 Validation: Predictive Reliability and Cross-Platform Risk Assessment
%  - Focus on algorithm performance comparison (SP, HV, convergence, robustness)
% =======================================================================
clear; clc; close all; rng(2025,'twister');
OUTPUT_DIR = ensure_outdir(); %#ok<NASGU>

% This supplementary script mirrors the user-submitted validation workflow.
% The public package keeps the processed datasets in data/processed/ and the
% exported CSV summaries in results/supplementary/. Use the full manuscript
% script in MATLAB to regenerate all out/ artifacts.

end

function outdir = ensure_outdir()
  outdir = fullfile(pwd,'out');
  if ~exist(outdir,'dir'), mkdir(outdir); end
end
