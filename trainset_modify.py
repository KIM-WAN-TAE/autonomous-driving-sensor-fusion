import os

images_dir = '/home/macaron/바탕화면/MORAI_DATASET/train/images'
labels_dir = '/home/macaron/바탕화면/MORAI_DATASET/train/labels'

# Get a list of all files in the images directory
all_images = os.listdir(images_dir)

# Get a list of all files in the labels directory
all_labels = os.listdir(labels_dir)

# Filter out only the files with ".jpg" extension
jpg_files = [file for file in all_images if file.endswith('.jpg')]

# Filter out only the files with ".txt" extension
txt_files = [file for file in all_labels if file.endswith('.txt')]

# Set to store unique labels
unique_labels = set()

# Iterate through each txt file
for txt_file in txt_files:
    # Read the content of the txt file
    with open(os.path.join(labels_dir, txt_file), 'r') as f:
        lines = f.readlines()

    # Check each line for label
    for i, line in enumerate(lines):
        label = line.split()  # Extract the label from the line
        unique_labels.add(label[0])  # Add label to set of unique labels
        
        # If label is 0, delete the corresponding image and label file
        if label[0] == '0':
            image_filename = os.path.splitext(txt_file)[0] + '.jpg'
            os.remove(os.path.join(images_dir, image_filename))
            os.remove(os.path.join(labels_dir, txt_file))
            print(f"Deleted image '{image_filename}' and its label file '{txt_file}' because label is 0.")
        
        # If label is 2, modify the label to 1
        elif label[0] == '2':
            # Modify the label in the label file
            label[0] = '1'
            lines[i] = ' '.join(label) + '\n'
            with open(os.path.join(labels_dir, txt_file), 'w') as f:
                f.writelines(lines)
            print(f"Modified label in '{txt_file}' from 2 to 1.")

# Print unique labels
print("Unique labels in the dataset:", unique_labels)
