% Minimal Octave replacement for MATLAB Mapping Toolbox polybool().
% Only the 'intersection' operation of two CONVEX polygons is supported,
% which is all MOTBeyondPixels needs (get3D3DMatchScore / get3D2DMatchScore
% intersect convex hulls and axis-aligned boxes).
% Implementation: Sutherland-Hodgman clipping.
% Added for the OSRR replication (not part of the upstream repository).
function [xo, yo] = polybool(op, x1, y1, x2, y2)
  if ~strcmpi(op, 'intersection') && ~strcmpi(op, 'and')
    error('polybool (replication shim): only ''intersection'' is implemented');
  end
  P = clean_poly(x1(:), y1(:));   % subject
  C = clean_poly(x2(:), y2(:));   % clip (convex)
  if size(P,1) < 3 || size(C,1) < 3
    xo = zeros(3,1); yo = zeros(3,1); return;   % empty -> zero-area polygon (Octave polyarea([]) errors)
  end
  % make clip polygon counter-clockwise
  if signed_area(C) < 0
    C = flipud(C);
  end
  out = P;
  nc = size(C,1);
  for e = 1:nc
    if isempty(out), break; end
    a = C(e,:); b = C(mod(e,nc)+1,:);
    inp = out; out = zeros(0,2);
    np = size(inp,1);
    for k = 1:np
      cur = inp(k,:); prv = inp(mod(k-2,np)+1,:);
      cin = side(a,b,cur) >= 0; pin = side(a,b,prv) >= 0;
      if cin
        if ~pin
          out(end+1,:) = isect(prv,cur,a,b);
        end
        out(end+1,:) = cur;
      elseif pin
        out(end+1,:) = isect(prv,cur,a,b);
      end
    end
  end
  if size(out,1) < 3
    xo = zeros(3,1); yo = zeros(3,1);   % empty intersection -> zero-area polygon
  else
    xo = out(:,1); yo = out(:,2);
  end
end

function P = clean_poly(x, y)
  P = [x y];
  P = P(all(isfinite(P),2),:);
  if size(P,1) > 1 && all(P(1,:) == P(end,:))
    P(end,:) = [];
  end
end

function s = signed_area(P)
  x = P(:,1); y = P(:,2);
  s = 0.5*sum(x.*circshift(y,-1) - circshift(x,-1).*y);
end

function s = side(a, b, p)
  s = (b(1)-a(1))*(p(2)-a(2)) - (b(2)-a(2))*(p(1)-a(1));
end

function q = isect(p1, p2, a, b)
  d1 = side(a,b,p1); d2 = side(a,b,p2);
  t = d1/(d1-d2);
  q = p1 + t*(p2-p1);
end
