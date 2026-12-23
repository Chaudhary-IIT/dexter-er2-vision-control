function img = er2_mock_image(P)
% 640x480 grey image with a green dot at every row of P.
[X, Y] = meshgrid(1:640, 1:480);
dots = false(480, 640);
for i = 1:size(P, 1), dots = dots | (X - P(i, 1)).^2 + (Y - P(i, 2)).^2 < 36; end
rgb = [90 255 110];
img = 70 * ones(480, 640, 3, 'uint8');
for c = 1:3
    plane = img(:, :, c);
    plane(dots) = rgb(c);
    img(:, :, c) = plane;
end
end
