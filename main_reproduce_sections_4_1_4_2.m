function main_reproduce_sections_4_1_4_2()
%% =======================================================================
%  Full manuscript reproduction entry (Sections 4.1 + 4.2)
%  Recommended order:
%    1) Section 4.1 digital-twin validation and co-optimization
%    2) Section 4.2 predictive reliability and baseline comparison
% ========================================================================
clear; clc;
fprintf('Running Section 4.1 digital-twin workflow...\n');
main_validate_chassis_sec4();

fprintf('Running Section 4.2 predictive comparison workflow...\n');
main_validate_sec42_paper_vs_baselines();

fprintf('Done. Please check ./out or the repository results/ folders.\n');
end
