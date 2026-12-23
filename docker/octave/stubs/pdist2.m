function d = pdist2 (a, b)
% Stand-in for the toolbox function: Euclidean distances between the rows of a and b.
  d = sqrt (sum ((permute (a, [1 3 2]) - permute (b, [3 1 2])) .^ 2, 3));
endfunction
