import pygame, os, time
from OccupancyGridMap import SonarImage, OGMPointcloud, PotentialField
import matplotlib.pyplot as plt

def get_sonar_origins():
    #determines the sonar origin from the naming convention of the filenames in the data folder
    #returns a list of 1x3 arrays containing filename, xOrigin, yOrigin
    filenameList = (os.listdir("data/"))
    filenameList.sort()
    outList = []
    for filename in filenameList:
        coordstr = filename[4:-7]
        if coordstr[0] == "1":
            yOrigin = int(coordstr[0:3])
            xOrigin = int(coordstr[3:])
        else:
            yOrigin = int(coordstr[0:2])
            xOrigin = int(coordstr[2:])
        outList.append([filename[:-4], xOrigin, yOrigin])
    return outList

def draw_next_image(fileList, filePointer, PCL):
    filename, xOrigin, yOrigin = fileList[filePointer]
    sonarImage = SonarImage(3,3)
    print("Started loading image {}".format(filename))
    sonarImage.load(filename)
    if PCL.pointSize > 1:
        averagedImage = sonarImage.spatial_average2(PCL.pointSize)
    else:
        averagedImage = sonarImage
    print("Started processing into PCL")
    if PCL.check_FoV == True:
        TempPCL = OGMPointcloud(PCL.pointSize, PCL.point_padding, PCL.recency_method)
        TempPCL.add_sonar_image(averagedImage, xOrigin, yOrigin)
        bBox = TempPCL.find_bounding_box()
        PCL.add_sonar_image(averagedImage, xOrigin, yOrigin, bBox=bBox)
    else:
        PCL.add_sonar_image(averagedImage, xOrigin, yOrigin)
    print("Finished")
    return PCL

def draw_sonar_origins(fileList, filePointer, xMin, yMin):
    for i in range(filePointer+1):
        filename, xOrigin, yOrigin = fileList[i]
        pygame.draw.circle(screen, (255,0,0), (200-xOrigin-xMin,yOrigin-yMin), 5)

def calc_and_show_potential_field(PCL, sonarGlobalTuple):
    print("Calculating pot field")
    potField = PotentialField((400,300),pointSize=PCL.pointSize, influence=50, decay_function="exponential",
                              max_potential_factor=1, sonarGlobalTuple=sonarGlobalTuple, forwardStrength=1)
    potField.add_point_fields_to_global_field(PCL)
    potField.show_vector_field(PCL)

def draw_path(path):
    """A function that draws a 1 pixel square on every point in a list - this list represents the suggested path for the sonar"""
    for point in path:
        pygame.draw.rect(screen, (0,0,255), (point[0], point[1], 2, 2))

def save_screen(fileList, filePointer):
    filename = str(fileList[filePointer][0][2:4]) +'/' + fileList[filePointer][0][0]+'.png'
    pygame.image.save(screen, filename)

def draw_PCL_points(PCL, xMin=-50, yMin=-50):
    for point in PCL.points:
        pointx,pointy = point["globalX"], point["globalY"]
        drawx, drawy = pointx-xMin, pointy-yMin
        intensity = point["currentIntensity"]
        colour = (intensity,intensity,intensity)
        size = PCL.pointSize
        pygame.draw.rect(screen, colour, (drawx,drawy,size,size))

#Setting up the pointcloud and initialising file list 
pygame.init()
screen = pygame.display.set_mode((800,600))
PCL = OGMPointcloud(pointSize=5, point_padding=True, recency_method="fib", check_FoV=True)
fileList = get_sonar_origins()
print(fileList)
draw_next_image(fileList, 0, PCL)
filePointer = 0
autoSave = True

#drawing squares onto pygame surface for every point in the pointcloud with grey intensity corresponding to the intensity of the point
running = True
while running:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False
        if event.type == pygame.KEYDOWN:
            if event.key == pygame.K_RIGHT and filePointer < len(fileList)-1:
                PCL = draw_next_image(fileList, filePointer+1, PCL)
                PCL.calculate_current_intensities()
                print("number of points is " + str(len(PCL.points)))
                filePointer += 1
            if event.key == pygame.K_s:
                filename = str(input("Enter filename to save pointcloud to (without extension): "))
                pygame.image.save(screen, filename+".png")
            if event.key == pygame.K_m:
                filename, xOrigin, yOrigin = fileList[filePointer]
                calc_and_show_potential_field(PCL, (xOrigin, yOrigin))
    if autoSave == True and filePointer < len(fileList)-1 and int(time.time())%3==0:
        xOrigin, yOrigin = fileList[filePointer][1], fileList[filePointer][2]      
        PCL = draw_next_image(fileList, filePointer+1, PCL)
        PCL.calculate_current_intensities()
        draw_PCL_points(PCL)
        pygame.draw.circle(screen, (255,0,0), (200-xOrigin+50, yOrigin+50), 5) 
        save_screen(fileList, filePointer)
        filePointer +=1
    screen.fill((0,0,0))
    #b_box = PCL.find_bounding_box()
    #xMin = b_box[0]
    #yMin = b_box[2]
    draw_PCL_points(PCL)
    #draw_sonar_origins(fileList, filePointer, xMin, yMin)
    pygame.display.flip()
