#Doesn't do anything on its own, but stores classes to be used in main.py

import rospy, math, ros_numpy, os
import numpy as np
import matplotlib.pyplot as plt
from math import pi

class SonarImage(object):

    """This class defines a sonar image as a 2d array of intensities, arranged so that it can be displayed as an image,
      and the methods for creating, showing, updating it and saving it"""

    def __init__(self, startingXmax, startingYmax, selfNoiseState='n', blockSize=1, resolution=3):
        self.selfNoiseState = selfNoiseState #can be w for write, r for read or n for none
        self.block_size = blockSize
        self.resolution = resolution
        self.width = 2*startingXmax*10**(self.resolution-1)
        self.height = 2*startingYmax*10**(self.resolution-1)
        self.rawIntensities = np.zeros((self.height,self.width))
        self.range = None 
        self.selfNoiseFunctionObj = None #object instantiated when range is determined by the first scan slice recieved
    
    def writeSelfNoise(self, pc_array):
        bins = []
        for point in pc_array:
            bins.append(point[3]) #assume pc_array is ordered by range
        self.selfNoiseFunctionObj.range = self.range
        self.selfNoiseFunctionObj.add_bins_to_collection(bins)
        if rospy.get_rostime().secs%10 == 0:
            self.selfNoiseFunctionObj.save()
    
    def readSelfNoiseAndModifyBins(self, pc_array):
        self.selfNoiseFunctionObj.load()
        # rospy.loginfo(self.selfNoiseFunctionObj.result)
        NoiseFunctionRanges = self.selfNoiseFunctionObj.result['range']
        NoiseFunctionIntensities = self.selfNoiseFunctionObj.result['noiseIntensity']
        modifiedpc_array = []
        for i in range(len(pc_array)):
            point = pc_array[i]
            rangeVal = round((point[0]**2+point[1]**2)**0.5,2)
            # rospy.loginfo(rangeVal)
            for j in range(len(NoiseFunctionRanges)):
                if round(NoiseFunctionRanges[j],2) == rangeVal:
                    modifiedIntensity = point[3] - (NoiseFunctionIntensities[i]*1.25)
                    if modifiedIntensity < 0:
                        modifiedIntensity = 0
                    break
            modifiedPoint = [point[0], point[1], point[2], modifiedIntensity]
            modifiedpc_array.append(modifiedPoint)
        return modifiedpc_array
    
    def update(self, pc_array_msg):
        #initially, this assumes that the pointcloud is observed from the origin
        #the origin is in the centre of the image
        pc_array = self.pc_msg_to_array(pc_array_msg)
        if self.range == None:
            lastPoint = pc_array[-1]
            self.range = round((lastPoint[0]**2+lastPoint[1]**2)**0.5,1)
            self.selfNoiseFunctionObj = SelfNoiseFunction(range=self.range)
            rospy.loginfo("range is now: " + str(self.range) + "NoiseFunc instantiated with this range")
        if self.selfNoiseState == 'w':
            self.writeSelfNoise(pc_array)
        elif self.selfNoiseState == 'r' and self.range != None:
            pc_array = self.readSelfNoiseAndModifyBins(pc_array)
        for i in range(0, len(pc_array)-1):
            point = pc_array[i]
            #a point is a 1x4 array, with fields x,y,z,intensity
            #goal is to place the intensity at the correct place on the OGM
            xPos, yPos = self.positionConverter(point[0], point[1], self.resolution)
            #rospy.loginfo("xPos: {}, yPos: {}, int: {}".format(xPos, yPos, point[3]))
            self.rawIntensities[xPos][yPos] = point[3]
    
    def show(self):
        #normalisedIntensities = self.intensityNormaliser()
        plt.imshow(self.rawIntensities, cmap='gray')
        plt.draw()
        plt.pause(0.001)

    def display(self):
        ## A version of show that keeps plot open - for use with opening saved raw intensity files
        #normalisedIntensities = self.intensityNormaliser(self.rawIntensities)
        plt.imshow(self.rawIntensities, cmap='gray')
        plt.show()

    def save(self, filename):
        rawFilename = filename+"Raw"
        imageFilename = filename
        avgImageFilename = filename+"Avg"
        #save the raw intensities as a csv
        pathfromIP_ws = "src/pc_talk_listen/src/data/"
        path = pathfromIP_ws + rawFilename + ".csv"
        np.savetxt(path, self.rawIntensities, delimiter=',')
        rospy.loginfo("Raw intensities saved as "+path)
        #save the sonar image as a png
        plt.imsave(pathfromIP_ws+imageFilename+".png", self.rawIntensities, cmap='gray')
        rospy.loginfo("Sonar image saved as "+pathfromIP_ws+imageFilename+".png")
        #save the averaged sonar image as a png
        averagedIntensities = self.spatial_average(6)
        plt.imsave(pathfromIP_ws+avgImageFilename+".png", averagedIntensities, cmap='gray')
        rospy.loginfo("Averaged sonar image saved as "+pathfromIP_ws+avgImageFilename+".png")
    
    def load(self, filename=None, display=False):
        if filename == None:
            filename = str(input("Enter filename (without extension): "))
        abspath = "data/" + filename + ".csv"
        print(abspath)
        rawIntensities = np.genfromtxt(abspath, delimiter=',')
        normalisedIntensities = self.intensityNormaliser(rawIntensities)
        self.rawIntensities = normalisedIntensities
        if display:
            self.display() #blocking

    def pc_msg_to_array(self, pointcloud_msg):
        pc_array = ros_numpy.point_cloud2.pointcloud2_to_array(pointcloud_msg)
        return pc_array

    def positionConverter(self, x, y, resolution, xOrigin=None, yOrigin=None):
        #takes a pair of world coordinates (relative to sonar) and converts to coordinates in image array
        if xOrigin == None and yOrigin == None:
            xOrigin = self.width/2
            yOrigin = self.height/2
        xRound, yRound = round(x, self.resolution), round(y, self.resolution)
        xPixel, yPixel = int(xRound*10**(resolution-1)), int(yRound*10**(resolution-1))
        xOut = xOrigin+xPixel
        yOut = yOrigin+yPixel
        return xOut,yOut
    
    def findMinAndMaxIntensity(self, rawIntensities):
        rawIntensities = np.array(rawIntensities)
        minInte = np.min(rawIntensities)
        maxInte = np.max(rawIntensities)
        return minInte, maxInte

    def intensityNormaliser(self, rawIntensities=None):
        if rawIntensities is None:
            rawIntensities = self.rawIntensities
        minI, maxI = self.findMinAndMaxIntensity(rawIntensities)
        #print("Min intensity: {}, Max intensity: {}".format(minI, maxI))
        intensityRange = maxI-minI
        normalisedIntensities = []
        for row in rawIntensities:
            newRow = []
            for intensity in row:
                normalisedIntensity = ((intensity - minI)/intensityRange)*255
                newRow.append(normalisedIntensity)
            normalisedIntensities.append(newRow)
        return np.array(normalisedIntensities)
    
    def spatial_average(self, blockSize):
        #A function that splits the OGM into square blocks of a given size, and assigns the intensity
        # of each pixel in the block to be the average (for now, consider other distributions) in the block
        averagedOGM = np.zeros(np.shape(self.rawIntensities),dtype=np.int32)
        start = int(math.ceil(float(blockSize)/2))
        for i in range(start, len(self.rawIntensities)-blockSize, blockSize):
            row = self.rawIntensities[i]
            for j in range(start, len(row)-blockSize, blockSize):
                mean = self.averaging_function(self.get_Block_Values(blockSize, [i,j]))
                if mean <0:
                    print("Negative mean at ", i, j)
                    mean = mean *-1
                #print("The mean of block at %i, %i, is %i",i,j,mean)
                averagedOGM = self.set_Block_Values(blockSize, [i,j], averagedOGM, mean)
        
        return averagedOGM
    
    def spatial_average2(self, blockSize):
        #A version of spatial average that returns a new sonar image with a shrunken raw Intnensity 2d array (shrink factor=blocksize**2)
        shrunkImage = []
        start = int(math.ceil(float(blockSize)/2))
        for i in range(start, len(self.rawIntensities)-blockSize, blockSize):
            row = self.rawIntensities[i]
            newRow = []
            for j in range(start, len(row)-blockSize, blockSize):
                mean = self.averaging_function(self.get_Block_Values(blockSize, [i,j]))
                if mean <0:
                    print("Negative mean at ", i, j)
                    mean = mean *-1
                newRow.append(mean)
            shrunkImage.append(newRow)
        averagedImage = SonarImage(3,3,blockSize=self.block_size)
        averagedImage.rawIntensities = shrunkImage
        averagedImage.height, averagedImage.width = len(averagedImage.rawIntensities), len(averagedImage.rawIntensities)
        return averagedImage
    
    def find_top_n_values(self, n, array):
        length = len(array)
        sortedArray = sorted(array)
        for val in sortedArray[length-n:]:
            if val < 0:
                print(sortedArray[length-n:])
        return sortedArray[length-n:]

    def averaging_function(self, blockValues):
        n = int(len(blockValues)/4)
        return np.mean(self.find_top_n_values(n,blockValues))
    
    def get_Block_Values(self, blockSize, coords):
        blockRange = int(math.floor(float(blockSize)/2))
        blockValues = []
        for row in self.rawIntensities[(coords[0]-blockRange):(coords[0]+blockRange+1)]:
            for value in row[coords[1]-blockRange:coords[1]+blockRange+1]:
                blockValues.append(value)
        return blockValues
    
    def set_Block_Values(self, blockSize, coords, inputOGM, num):
        blockRange = int(math.floor(float(blockSize)/2))
        outputOGM = inputOGM.view()
        for row in range(coords[0]-blockRange,coords[0]+blockRange+1):
            for col in range(coords[1]-blockRange,coords[1]+blockRange+1):
                outputOGM[row][col] = num
        return outputOGM
    
class SelfNoiseFunction(object):
    """This class stores sets of bins collected over time. It numerically integrates over these sets of bins to attempt to find a function
    that represents the spatial distribution of self-noise generated by the sonar. This function can then be subtracted from the live data to
    eliminate self-noise. This does not remove noise due to watery randomness (suspended sediment, fish etc - this could be removed by
    short-term temporal integration of live data) or harmonics reflected from real objects which produce signatures beyond the object"""
    def __init__(self, maxSize=100, range=3):
        self.nbins = 400 # default value, but the class automatically detects if there is a different value, so no need to pass into constructor
        self.binsCollection = []
        self.maxSize = maxSize
        self.range = range
        self.result = None
    
    def add_bins_to_collection(self,bins):
        # Takes an array of bins and adds it to the collection
        # If the collection is already at max size, discard the first set in the collection
        # If this is the first array, set nbins to the length of bins (this assumes that nbins won't change during sonar operation)
        if self.binsCollection == []:
            self.nbins = len(bins)
        if len(self.binsCollection) >= self.maxSize:
            self.binsCollection.pop(0)
        self.binsCollection.append(bins)

    def integrate_collection(self):
        #rospy.loginfo(self.range)
        temp = np.zeros(self.nbins)
        for binArray in self.binsCollection:
            for i in range(self.nbins):
                intensityVal = binArray[i]
                temp[i] += intensityVal
        temp2 = []
        for i in range(self.nbins):
            rangeVal = round((float(i)/float(self.nbins))*float(self.range),2)
            temp2.append((rangeVal,temp[i]/len(self.binsCollection)))
        result = np.array(temp2,dtype=[("range",np.float32),("noiseIntensity",np.float32)])
        return result
    
    def smooth_data(self, data, averagingWindow):
        # A function that takes in the output of integrate_collection and smooths the noiseIntensity by averaging over a sliding window of a given size
        smoothedData = []
        for i in range(len(data)):
            rangeVal = data[i][0]
            windowMin = max(0, i - int(averagingWindow/2))
            windowMax = min(len(data)-1, i + int(averagingWindow/2))
            windowVals = [data[j][1] for j in range(windowMin, windowMax+1)]
            smoothedNoiseVal = np.mean(windowVals)            
            smoothedData.append((rangeVal, smoothedNoiseVal))
        return np.array(smoothedData, dtype=[("range",np.float32),("noiseIntensity",np.float32)])
    
    def show(self, data):
        # A blocking function that shows the self noise function
        #plt.close('all')
        y = data["noiseIntensity"]
        x = data["range"]
        plt.plot(x,y)
        plt.show()
    
    def save(self):
        data = self.integrate_collection()
        self.show(data) # show the unaverage function
        self.result = self.smooth_data(data, 5)
        np.savetxt("SelfNoiseFunction"+".csv", self.result, header="range,noiseIntensity")
        rospy.loginfo("Saved SelfNoiseFunction")
        self.show(self.result) # show the smoothed function

    def load(self):
        NoiseFuncDtype = np.dtype([("range", np.float32), ("noiseIntensity", np.float32)])
        data = np.loadtxt("SelfNoiseFunction.csv",dtype=NoiseFuncDtype, skiprows=1)
        self.result = data
        #self.show()

class OGMPointcloud(object):
    """A class that stores an unordered list of points where each point is a dictionary with keys globalX, globalY, 
    intensity list (a list of all intensity values observed at that global point) and current intensity
    (the sum of observed intensities weighted by recency)
    """
    def __init__(self, pointSize=1, point_padding=False, recency_method="avg", check_FoV=False):
        self.points = []
        self.recency_method = recency_method
        self.pointSize = pointSize #the size in pixels to draw each point - correlates with block size used in averaging func
        self.num_of_images_added = 0
        self.point_padding = point_padding # if true, zeros are added to intensity lists of existing points when no new data is recieved for that point
        self.check_FoV = check_FoV # if true, points outside the field of view of new sonar image will not be padded
    
    def add_point(self, globalX, globalY, intensity):
        # A function that adds a point to the pointcloud. If a point with the same globalX and globalY already exists, it adds the intensity to the existing point's intensity list
        for point in self.points:
            if point["globalX"] == globalX and point["globalY"] == globalY:
                point["intensityList"].append(intensity)
                return
        newPoint = {"globalX": globalX, "globalY": globalY, "intensityList": [intensity], "currentIntensity": intensity}
        self.points.append(newPoint)
    
    def set_image_bounding_box(self, SonarImage, sonarOriginX, sonarOriginY):
        Temp_PCL = OGMPointcloud(pointSize=self.pointSize, point_padding=self.point_padding, recency_method=self.recency_method)
        Temp_PCL.add_sonar_image(SonarImage, sonarOriginX, sonarOriginY)
        return Temp_PCL.find_bounding_box()
    
    def check_point_in_image_FOV(self, boundingBox, point):
        #print("Check Point called")
        # A function that checks if a point is within the field of view of the sonar image currently being added to the pointcloud, based on the bounding box of the image
        if self.check_FoV == False:
            return True
        if boundingBox == None or (point["globalX"] >= boundingBox[0] and point["globalX"] <= boundingBox[1] and point["globalY"] >= boundingBox[2] and point["globalY"] <= boundingBox[3]):
            return True
        else:
            if boundingBox != None:
                #print("Point at {}, {} is outside of bounding box".format(point["globalX"], point["globalY"]))
                pass
            return False

    def add_sonar_image(self, SonarImage, sonarOriginX, sonarOriginY, bBox=None):
        # A function that takes in a SonarImage and the global coordinates of the sonar origin, and adds all points from the SonarImage to the pointcloud with the correct global coordinates
        # Global coord origin is set in the top left of the tank, with global x and global y increasing in the right and down directions respectively.
        """Sonar image is to be a SonarImage object loaded from a raw intensity file, with sonarOriginY and sonarOriginX set to the first and second pair of digits in the filename"""
        self.num_of_images_added += 1
        for i in range(len(SonarImage.rawIntensities)):
            for j in range(len(SonarImage.rawIntensities[i])):
                intensity = SonarImage.rawIntensities[i][j]
                if intensity > 0:
                    localY = (i - (SonarImage.height/2))*self.pointSize
                    localX = (j - (SonarImage.width/2))*self.pointSize
                    globalX = localX + (200 - sonarOriginX) #tank width is 200cm
                    globalY = localY + sonarOriginY
                    self.add_point(globalX, globalY, intensity)
        #if self.pointSize > 1 and self.point_padding:
        if self.point_padding:
            for point in self.points:
                #print("Padding")
                if len(point["intensityList"]) < self.num_of_images_added and self.check_point_in_image_FOV(bBox, point):
                    point["intensityList"].append(0)
                

    def find_bounding_box(self):
        # A function that finds the bounding box of the pointcloud, which can be used for display purposes
        minX, maxX = self.points[0]["globalX"], self.points[0]["globalX"]
        minY, maxY = self.points[0]["globalY"], self.points[0]["globalY"]
        for point in self.points:
            if point["globalX"] < minX:
                minX = point["globalX"]
            elif point["globalX"] > maxX:
                maxX = point["globalX"]
            if point["globalY"] < minY:
                minY = point["globalY"]
            elif point["globalY"] > maxY:
                maxY = point["globalY"]
        return minX, maxX, minY, maxY
    
    def calculate_current_intensities(self):
        print("Using recency method: {}".format(self.recency_method))
        if self.recency_method == "avg":
            self.calculate_current_intensities_avg()
        elif self.recency_method == "fib":
            self.calculate_current_intensities_fib()
    
    def calculate_current_intensities_fib(self):
        recency_weighting_num = 1.25
        fib = [recency_weighting_num**0,recency_weighting_num**1,recency_weighting_num**2,recency_weighting_num**3,recency_weighting_num**4,recency_weighting_num**5,
               recency_weighting_num**6,recency_weighting_num**7,recency_weighting_num**8,recency_weighting_num**9,recency_weighting_num**10,recency_weighting_num**11]
        for point in self.points:
            intensityList = np.array(point["intensityList"])
            if len(intensityList) != 1:
                subFib = np.array(fib[:len(intensityList)],dtype=np.float32)
                subFib = subFib / np.sum(subFib)
                if len(intensityList)>2:
                    #print(intensityList, subFib, np.dot(intensityList, subFib))
                    pass
                point["currentIntensity"] = np.dot(intensityList, subFib)

    def calculate_current_intensities_avg(self):
        #A function that sets the current intensity to the average of intensity list for all points in the pointcloud
        for point in self.points:
            if len(point["intensityList"]) > 1:
                intensityList = np.array(point["intensityList"])
                point["currentIntensity"] = np.mean(intensityList)

class PotentialField(object):
    def __init__(self, size, pointSize=1, influence=10, decay_function="linear", max_potential_factor=255, forwardStrength=1, downStrength=1, sonarGlobalTuple=(0,0), add_virtual_objects=True):
        self.size = size #A tuple of the height, width of the field in pixels
        self.pointsize = pointSize #The size of the points in the pointcloud
        self.fieldArray = np.zeros(self.size)
        self.influence = influence
        self.decay_function = decay_function
        self.max_potential_factor = max_potential_factor
        self.forwardStrength = forwardStrength
        self.downStrength = downStrength
        self.sonarGlobalX, self.sonarGlobalY = sonarGlobalTuple[0], sonarGlobalTuple[1]
        self.addVirtualObjects = add_virtual_objects

    def add_point_fields_to_global_field(self, PCL):
        """A function that iterates through the points in the pointfield and adds a field to the global field
        The specifics of the field are determined by the following rules (defined in the class init):
        Influence - the radius of the point field, beyond this, no potential is added
        Decay - the function that determines how pointfield potential decays with distance
        Maximum - the maximum potential at the origin of the point, a function of the point intensity"""
        bBox = PCL.find_bounding_box()
        xMin, yMin = bBox[0],bBox[2]
        sonarX, sonarY = (200-self.sonarGlobalX)-xMin, self.sonarGlobalY-yMin
        for point in PCL.points:
            globalCentreX, globalCentreY = self.determine_centre_location(point)
            centreX, centreY = (globalCentreX-xMin), (globalCentreY-yMin) #this is necessary to transform from point coordinate system (which centres on TL corner of tank), to field coords which centre on TL of produced image
            intensity = point["currentIntensity"]
            self.add_object(centreX, centreY, intensity)
        print("Finished plotting objects")
        self.add_global_fields(sonarX, sonarY)
        print("Finished adding global fields")

    def add_object(self, pointCentreX, pointCentreY, intensity):
        for i in range(self.influence*-1, self.influence):
            for j in range(self.influence*-1, self.influence):
                radius = int(i**2+j**2)**0.5 #radius is distance of field point from the centre coord of pointcloud point
                if radius <= self.influence:
                    pointX, pointY = pointCentreX+i, pointCentreY + j
                    if (0 <= pointX < self.size[1]) and (0 <= pointY < self.size[0]): #checking if field point is actually within the size of the potential field
                        if self.decay_function == "linear":
                            potential = self.linear_decay(intensity, radius)
                            self.fieldArray[pointY][pointX] += potential
                        elif self.decay_function == "exponential":
                            potential = self.exponential_decay(intensity, radius)
                            self.fieldArray[pointY][pointX] += potential
                    else:
                        pass #dont bother faffing with potentials that aren't in the shape of the potential field

    def linear_decay(self, intensity, radius):
        maxPot = intensity*self.max_potential_factor
        return maxPot-maxPot*(radius/self.influence)
    
    def exponential_decay(self, intensity, radius):
        maxPot = intensity*self.max_potential_factor
        return maxPot*(math.exp(-radius/10))
    
    def determine_centre_location(self, point):
        halfSize = float(self.pointsize)/2
        if halfSize > 1:
            offset = int(math.ceil(halfSize+1))
            return point["globalX"] + offset, point["globalY"] + offset
        else:
            return point["globalX"], point["globalY"]
    
    def add_global_fields(self, xLoc, yLoc):
        """Adds fields that pulls the sonar forwards and down"""
        print("Sonar location in field coords: {}, {}".format(xLoc, yLoc))
        maxIntensity = np.max(self.fieldArray)
        increment = maxIntensity / 200
        for i in range(self.size[0]):
            distanceFromSonar = i-yLoc #forwards is negative, backwards is positive. 0 at sonar location
            for j in range(self.size[1]):
                self.fieldArray[i][j] += maxIntensity/10 + distanceFromSonar*self.forwardStrength*increment
        for j in range(self.size[1]):
            distanceFromSonar = xLoc-j #right(down) is negative, left(up) is positive. 0 at sonar location
            for i in range(self.size[0]):
                self.fieldArray[i][j] += maxIntensity/10 + distanceFromSonar*self.downStrength*increment

    def static_point_checker(self):
        """This function checks for points in the vector field that have a vector magnitude less than a threshold(may indicate a local minima)
        This isn't especially usefully currently, as it really needs a numerical divergence calculation, but none is available"""
        threshold = 5
        static_point_list = []
        dy, dx = np.gradient(self.fieldArray)
        for i in range(len(dx)):
            for j in range(len(dx[i])):
                vectorMagnitude = (dx[i][j]**2 + dy[i][j]**2)**0.5
                if vectorMagnitude < threshold:
                    static_point_list.append((i,j))
        for stat_point in static_point_list:
            i,j = stat_point[0], stat_point[1]
            for other_stat_point in static_point_list:
                if other_stat_point != stat_point and abs(i-other_stat_point[0]) < self.influence and abs(j-other_stat_point[1]) < self.influence:
                    static_point_list.remove(other_stat_point)
        if self.addVirtualObjects:
            for stat_point in static_point_list:
                self.add_object(stat_point[1], stat_point[0], 255)


    def show_vector_field(self, PCL):
        """A function that uses numpy to find the gradient of the scalar potential field. Returns a vector field"""
        #self.static_point_checker()
        #print("Finished making virtual objects")
        density = 4
        xMin, xMax, yMin, yMax = PCL.find_bounding_box()
        dy, dx = np.gradient(self.fieldArray)
        dx, dy = -dx, dy #we want the negative gradient, such that the vector points
        x = np.arange(0, self.size[1], 1)
        y = np.arange(self.size[0], 0, -1)
        X, Y = np.meshgrid(x, y)
        sonarX, sonarY = (200-self.sonarGlobalX)-xMin, self.sonarGlobalY-yMin
        path = self.traverse_vector_field(sonarX, sonarY, dy, dx)
        smoothedPath = self.path_smoother(path)
        plt.quiver(X[::density, ::density], Y[::density, ::density], dx[::density, ::density], dy[::density, ::density])
        plt.show()
        plt.quiver(X[::density, ::density], Y[::density, ::density], dx[::density, ::density], dy[::density, ::density])
        plt.plot(zip(*path)[0], zip(*path)[1], color='red')
        plt.show()
        plt.quiver(X[::density, ::density], Y[::density, ::density], dx[::density, ::density], dy[::density, ::density])
        plt.plot(zip(*smoothedPath)[0], zip(*smoothedPath)[1], color='red')
        plt.show()
    
    def traverse_vector_field(self, startX, startY, dy, dx):
        maxPathLength = 500
        pathFineness = 1
        pointList = [(startX, self.size[0] - startY)]
        currentX, currentY = startX, startY
        localMinThreshold = 2
        pathFound = False
        cyclesFound = 0
        while not pathFound:
            while len(pointList)<maxPathLength:
                if (0<currentY<self.size[0]) and (0 < currentX < self.size[1]): #only continue if we're still within the potential field
                    localdy, localdx = dy[currentY][currentX], dx[currentY][currentX]
                    if (localdy**2 + localdy**2)**0.5<localMinThreshold:
                        escapeX = self.escape_altitude_finder(dy, dx, currentX, currentY, localMinThreshold)
                        print("Suspected local minimum at x={}, y={}, new x location set to {}".format(currentX, self.size[0] - currentY, escapeX))
                        currentX, currentY = escapeX, currentY
                        pointList.append((currentX, self.size[0] - currentY))
                    else:
                        directionTuple = self.direction_finder(localdy, localdx)
                        currentX, currentY = currentX + directionTuple[0]*pathFineness, currentY + directionTuple[1]*pathFineness*-1 #up is down and down is up
                        pointList.append((currentX, self.size[0] - currentY))#convert to BL corner origin for display purposes
                else:
                    return pointList #If a path is found to the edge before maxlength is reached, assume it is a good path and return it
            pointListWithoutCycles = self.cycle_eliminator(pointList)
            if pointListWithoutCycles == pointList:
                pathFound = True # if no cycles are found, the cycle eliminator returns the same list, which can then be returned
            else: #if there are cycles, reset the path to the point where the cycle begins (done in the cycle elim function) and move DL by escalating amount
                pointList = pointListWithoutCycles
                cyclesFound +=1
                currentX, currentY = currentX - cyclesFound*2, currentY + cyclesFound*2 #pulls left (increase in altitude) and up (goes forward)
        return pointList
    
    def cycle_eliminator(self, path):
        """Checks the path for cycles (repeated series of points). 
        If a cycle is found, points beyond its start are removed and the next path point is placed y pixels up"""
        maxCycleLength = 10
        n = 2
        while n<=maxCycleLength:
            for i in range(0, len(path)-n):
                if path[i:i+n]==path[i+n:i+2*n]:
                    print("Cycle of length {} found at index {}. Removing all points beyond this index".format(n,i))
                    path = path[:i+1]
                    return path
            n+=1
        print("no cycles found, returning original path")
        return path
    
    def escape_altitude_finder(self, dy, dx, currentX, currentY, threshold):
        for x in range(currentX, 0, -1):
            localdy, localdx = dy[currentY][x], dx[currentY][x]
            magnitude = (localdy**2 + localdx**2)**0.5
            direction = self.direction_finder(localdy, localdx)
            if direction != (1,0) and magnitude>threshold and (x!=currentX): #if direction is not right and magnitude is high enough (so that it won't just trigger another escape check), returns the x location (not the change)
                return x
        print("Could not find an altitude that escaped the local min")
        return currentX
    
    def path_smoother(self, path):
        """A function that takes a path (list of x,y tuples) and smooths it by removing points that are within a certain distance of each other, and replacing them with a point at the average location
        This is to remove sawtooth patterns caused by local minima avoidance behaviour"""
        smoothedPath = []
        smoothDistance = 30
        for i in range(0, len(path)-smoothDistance, smoothDistance):
            pointGroup = path[i:i+smoothDistance]
            startX, startY = pointGroup[0]
            endX, endY = pointGroup[-1]
            if 1 or (endX-startX)**2 + (endY-startY)**2 < smoothDistance**2: #if the start and end points of the group are within a certain distance, replace the group with a point at the average location
                meanLineXs = np.linspace(startX, endX, num=smoothDistance)
                meanLineYs = np.linspace(startY, endY, num=smoothDistance)
                print("Smoothed path old points: {}, new points: {}".format(pointGroup, list(zip(meanLineXs, meanLineYs))))
                for smoothPoint in zip(meanLineXs, meanLineYs):
                    smoothedPath.append(smoothPoint)
            else:
                smoothedPath.extend(pointGroup)
        return smoothedPath
            
    def direction_finder(self, dy, dx):
        theta = math.atan2(dy, dx)
        if -pi/8 < theta <= pi/8:
            return (1,0) # right
        elif pi/8 < theta <= 3*pi/8:
            return (1,1) # up right
        elif 3*pi/8 < theta <= 5*pi/8:
            return (0,1) # up
        elif 5*pi/8 < theta <= 7*pi/8:
            return (-1,1) # up left
        elif 7*pi/8 < theta <= 9*pi/8 or -9*pi/8 < theta <= -7*pi/8:
            return (-1,0) # left
        elif -7*pi/8 < theta <= -5*pi/8:
            return (-1,-1) # down left
        elif -5*pi/8 < theta <= -3*pi/8:
            return (0,-1) # down
        elif -3*pi/8 < theta <= -pi/8:
            return (1,-1) # down right
        
    def show(self):
        plt.imshow(self.fieldArray)
        plt.show()