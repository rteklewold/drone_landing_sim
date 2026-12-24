import cv2

marker_id = 0
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

img = cv2.aruco.generateImageMarker(dictionary,marker_id, 600)
img = cv2.copyMakeBorder(img, 100, 100, 100, 100, cv2.BORDER_CONSTANT, value=(255, 255, 255))
print("Dimension of marker: ", img.shape)
cv2.imwrite("images/marker_{}.png".format(marker_id), img)
cv2.imshow("marker", img)
cv2.waitKey(0)