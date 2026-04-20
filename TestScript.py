import matplotlib.pyplot as plt
import numpy as np

x = np.arange(0, 100, 1)
y = np.arange(150, 0, -1)

X, Y = np.meshgrid(x, y)

#print(X, Y)

Z = X**2 + Y**2

plt.imshow(Z)
plt.show()

#print(np.gradient(Z))

dy, dx = np.gradient(Z)
dx, dy = -dx, dy
density = 3
# plt.quiver(Y, X, dy, dx)
# plt.show()
plt.quiver(Y[::density, ::density], X[::density, ::density], dy[::density, ::density], dx[::density, ::density])
plt.show()