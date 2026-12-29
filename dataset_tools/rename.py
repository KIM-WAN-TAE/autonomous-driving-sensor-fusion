import os

def rename_files(folder_path):
    # 폴더 내 모든 파일 리스트를 얻기
    files = os.listdir(folder_path)
    
    # jpg와 json 파일을 모아놓을 딕셔너리
    file_pairs = {}
    
    # 파일을 순회하면서 jpg와 json 파일을 모아놓음
    for file in files:
        # 파일 확장자가 jpg나 json인 경우에만 처리
        if file.endswith('.jpg') or file.endswith('.json'):
            filename, extension = os.path.splitext(file)
            if filename not in file_pairs:
                file_pairs[filename] = {'jpg': None, 'json': None}
            if file.endswith('.jpg'):
                file_pairs[filename]['jpg'] = file
            elif file.endswith('.json'):
                file_pairs[filename]['json'] = file
    
    # 파일을 순회하면서 이름 변경
    count = 3098
    for filename, files in file_pairs.items():
        jpg_file = files['jpg']
        json_file = files['json']
        
        # 새 파일명 생성
        new_filename_jpg = f"morai_traffic_{count:05d}.jpg"
        new_filename_json = f"morai_traffic_{count:05d}.json"
        
        # 파일 이동 및 이름 변경
        if jpg_file is not None:
            os.rename(os.path.join(folder_path, jpg_file), os.path.join(folder_path, new_filename_jpg))
        if json_file is not None:
            os.rename(os.path.join(folder_path, json_file), os.path.join(folder_path, new_filename_json))
        
        # 순차적으로 count 증가
        count += 1

# 작업을 수행할 폴더 경로 지정
if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Rename matching image and JSON pairs in place")
    parser.add_argument("folder")
    rename_files(parser.parse_args().folder)
