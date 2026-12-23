function er2_hw_send(H, ang, ~)
% Mock of drivers/er2_hw_send.
persistent A
if isempty(A) || isempty(H), A = 90 * ones(1, 6); end
if isempty(H), return; end
if nargin > 1
    L = er2_hw_limits();
    k = ~isnan(ang);
    A(k) = round(min(max(ang(k), L.min(k)), L.max(k)));
end
er2_mock_arm('send', A);
end
